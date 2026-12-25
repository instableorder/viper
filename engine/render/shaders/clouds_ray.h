// Light in a cloud and the march along one ray, shared by the cloud shaders and the unit tests,
// which run these functions on the CPU. No textures or uniforms here: the includer defines what is
// read (here and in clouds_shape.h).
#ifndef VIPER_CLOUDS_RAY_H
#define VIPER_CLOUDS_RAY_H

#include "clouds_shape.h"

#ifdef __cplusplus
namespace viper::render::gpu {
#endif

// --- The includer's reads -------------------------------------------------------------------
// The volumes of light (clouds_light.h): optical depth towards the sun, and how open a point is to
// the sky (x) and to the lit ground (y), 0..1.
float cloud_sun_depth(vec3 at);
vec2 cloud_openness(vec3 at);
// Sunlight on a surface facing the sun `t` metres along the ray, without clouds.
vec3 cloud_sunlight(float t);

// --- Light ----------------------------------------------------------------------------------
VIPER_INLINE float henyey_greenstein(float g, float c) {
    float g2 = g * g;
    return (1.0f - g2) / (12.5663706f * pow(max(1.0f + g2 - 2.0f * g * c, 1e-4f), 1.5f));
}

// What a ray's light has in common all along it.
struct CloudLight {
    vec3 to_sun;    // unit vector in the field
    vec3 phase;     // cloud_phase of its angle to the sun
    vec3 from_sky;  // light from the whole sky, and from the whole ground
    vec3 from_ground;
};

// Sunlight in a cloud, as three kinds: scattered once or twice, a few times, and many times. The
// more often, the less it knows where it came from and the deeper it gets.
VIPER_CONST vec3 CLOUD_FADE = {1.5f, 0.85f, 0.18f};

VIPER_INLINE vec3 cloud_phase(float c) {
    vec3 phase = {1.1f * mix(henyey_greenstein(0.80f, c), henyey_greenstein(-0.25f, c), 0.35f),
                  2.48f * mix(henyey_greenstein(0.45f, c), henyey_greenstein(-0.15f, c), 0.45f),
                  0.76f * henyey_greenstein(0.12f, c)};
    return phase;
}

VIPER_INLINE float cloud_scattered(vec3 phase, float tau) {
    return phase.x * exp(-CLOUD_FADE.x * tau) + phase.y * exp(-CLOUD_FADE.y * tau) +
           phase.z * exp(-CLOUD_FADE.z * tau) + 0.0191f * exp(-0.035f * tau);
}

// Share of cloud_scattered that wide flat cloud keeps, for the sine of the sun's height: without it
// the cloud would send back more light than falls on it when the sun is under 30 degrees.
VIPER_INLINE float cloud_low_sun(float height) {
    return mix(0.6f, 1.0f, smoothstep(0.3f, 0.75f, height));
}

// --- The march ------------------------------------------------------------------------------
struct CloudQuality {
    float step;       // length of the steps in cloud, over the finest
    float growth;     // how much longer they get per metre of depth
    int sun_samples;  // on the way to the sun, before the stored depth takes over
    float sun_reach;  // how far they reach (m)
    int detail;       // CLOUD_DETAIL_*
    int sun_detail;   // the same on the way to the sun
};

struct CloudMarch {
    vec3 light;           // scattered to the eye
    float transmittance;  // of what lies behind
    float distance;       // m, the middle of what is seen of the cloud; 0 without cloud
};

VIPER_INLINE vec3 cloud_lit(vec3 at, vec4 map, float base, float footprint, float crease,
                            vec3 sunlight, CloudLight light, CloudQuality q) {
    float tau = 0.0f;
    float gone = 0.0f;
    // Each step to the sun is longer than the last by this factor.
    float grow = 1.7f;
    float part = q.sun_reach * (grow - 1.0f) / (pow(grow, float(q.sun_samples)) - 1.0f + 1e-6f);
    for (int i = 0; i < q.sun_samples; ++i) {
        vec3 to = at + light.to_sun * (gone + 0.5f * part);
        tau += cloud_point(to, map, base, max(footprint, 0.5f * part), q.sun_detail).density * part;
        gone += part;
        part *= grow;
    }
    tau = tau * CLOUD_EXTINCTION + cloud_sun_depth(at + light.to_sun * gone);
    vec2 open = cloud_openness(at);
    // A low sun spreads its light thinly over the flat top of wide cloud, though not over a side
    // that faces it. Such a top sees no ground.
    float spread =
        mix(1.0f, cloud_low_sun(light.to_sun.z), clamp(1.0f - 8.0f * open.y, 0.0f, 1.0f));
    // Between two lobes less of the sky is in view.
    float nook = mix(0.55f, 1.12f, crease) * 2.6f * 0.0795774715f;
    return sunlight * (cloud_scattered(light.phase, tau) * spread) +
           (light.from_sky * open.x + light.from_ground * open.y) * nook;
}

// From `start` to `end` metres along the ray, looking at most `samples` times.
VIPER_INLINE CloudMarch march_clouds(CloudRay ray, CloudLight light, CloudQuality q, float base,
                                     float start, float end, int samples) {
    vec3 dark = {0.0f, 0.0f, 0.0f};
    CloudMarch seen = {dark, 1.0f, 0.0f};
    float level = max(sqrt(max(1.0f - ray.climb * ray.climb, 0.0f)), 0.05f);
    float t = start;
    bool in_cloud = false;
    // Outside: the last point known to be, and how far inside a cloud the nearest found point is.
    float before = start;
    float before_inside = -1.0f;
    float after = -1.0f;
    float after_inside = 0.0f;
    // Inside: the last sample.
    float here_inside = 0.0f;
    float here_sigma = 0.0f;
    vec3 here_light = dark;
    bool unlit = true;  // here_light is not known
    vec3 sunlight = dark;
    float opacity = 0.0f;
    for (int left = samples; left > 0 && t < end; --left) {
        if (!in_cloud) {
            vec3 at = cloud_ray_at(ray, t);
            vec4 map = cloud_map(at);
            float reach = map.w * VIPER_CLOUDS_REACH_M;
            float footprint = ray.spread * t;
            float finest = clamp(0.0016f * t, 4.0f, 12.0f);
            if (after < 0.0f && reach > 100.0f) {
                before = t;
                before_inside = -reach;
                t += reach / level;
                continue;
            }
            CloudPoint c = cloud_point(at, map, base, max(footprint, finest), q.detail);
            float close = 1.0f + 0.5f * finest;
            if (c.inside <= 0.0f) {
                before = t;
                before_inside = c.inside;
                if (after < 0.0f) {
                    t += max(max(c.clear, reach / level), max(-c.inside, 4.0f * finest));
                    continue;
                }
            } else {
                if (t <= start || c.inside < close || t - before < close) {
                    in_cloud = true;
                    after = -1.0f;
                    here_inside = c.inside;
                    here_sigma = CLOUD_EXTINCTION * c.density;
                    sunlight = cloud_sunlight(t);
                    unlit = true;
                    if (t > start) {
                        // It begins a little nearer, on the straight line.
                        t -= (t - before) * c.inside / (c.inside - before_inside);
                        here_inside = 0.0f;
                        here_sigma = 0.0f;
                    }
                    continue;
                }
                after = t;
                after_inside = c.inside;
            }
            // Between a point outside and one inside: look where a straight line says it begins.
            if (after - before < close) {
                t = after;
                after = -1.0f;
                continue;
            }
            t = before + (after - before) *
                             clamp(before_inside / (before_inside - after_inside), 0.1f, 0.9f);
            continue;
        }
        float finest = clamp(0.0016f * t, 4.0f, 12.0f);
        float stride = q.step * finest * (1.0f + q.growth * max(here_inside, 0.0f));
        float next_t = min(t + stride, end);
        vec3 at = cloud_ray_at(ray, next_t);
        vec4 map = cloud_map(at);
        float footprint = ray.spread * next_t;
        CloudPoint c = cloud_point(at, map, base, max(footprint, 0.35f * stride), q.detail);
        // Light has to get about two march pixels into a cloud, or the edges of far ones are finer
        // than the pixels and shimmer when the head turns.
        float sigma = CLOUD_EXTINCTION * c.density;
        sigma = sigma / (1.0f + 2.0f * sigma * footprint);
        vec3 next_light = here_light;
        float share = 1.0f;
        if (c.density > 0.0f || unlit) {
            next_light = cloud_lit(at, map, base, footprint, c.crease, sunlight, light, q);
        }
        if (unlit) {
            here_light = next_light;  // the edge itself is too thin for its light to matter
            unlit = false;
        }
        if (c.density <= 0.0f) {
            // Both can be exactly 0: a step from the edge that ends on it.
            share = clamp(here_inside / max(here_inside - c.inside, 1e-6f), 0.0f, 1.0f);
        }
        float tau = 0.5f * (here_sigma + sigma) * share * (next_t - t);
        float through = exp(-tau);
        float weight = seen.transmittance * (1.0f - through);
        seen.light = seen.light + (here_light + next_light) * (0.5f * weight);
        seen.distance += weight * 0.5f * (t + next_t);
        opacity += weight;
        seen.transmittance *= through;
        if (seen.transmittance < 0.01f) {
            // What is left would look about the same.
            seen.light = seen.light + next_light * seen.transmittance;
            seen.transmittance = 0.0f;
            break;
        }
        t = next_t;
        here_inside = c.inside;
        here_sigma = sigma;
        here_light = next_light;
        if (c.density <= 0.0f) {
            in_cloud = false;
            before = t;
            before_inside = min(c.inside, -1.0f);
        }
    }
    if (opacity > 0.0f) {
        seen.distance = seen.distance / opacity;
    }
    return seen;
}

#ifdef __cplusplus
}  // namespace viper::render::gpu
#endif

#endif
