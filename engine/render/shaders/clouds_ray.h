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
    float glow_fade;  // how fast light astray in a cloud fades with the depth above it: 0.01 to 0.1
};

// Sunlight in a cloud, as three kinds: scattered once or twice, a few times, and many times. The
// more often, the less it knows where it came from and the deeper it gets.
VIPER_CONST vec3 CLOUD_FADE = {1.5f, 0.85f, 0.24f};

// Sunlight that shines out of the inside of a cloud, over that on its surface.
VIPER_CONST float CLOUD_GLOW = 0.085f;

VIPER_INLINE vec3 cloud_phase(float c) {
    vec3 phase = {1.1f * mix(henyey_greenstein(0.80f, c), henyey_greenstein(-0.25f, c), 0.35f),
                  2.48f * mix(henyey_greenstein(0.45f, c), henyey_greenstein(-0.15f, c), 0.45f),
                  0.76f * henyey_greenstein(0.12f, c)};
    return phase;
}

VIPER_INLINE float cloud_scattered(vec3 phase, float tau) {
    return phase.x * exp(-CLOUD_FADE.x * tau) + phase.y * exp(-CLOUD_FADE.y * tau) +
           phase.z * exp(-CLOUD_FADE.z * tau) + 0.015f * exp(-0.035f * tau);
}

// Share of cloud_scattered that wide flat cloud keeps, for the sine of the sun's height: without it
// the cloud would send back more light than falls on it when the sun is under 30 degrees.
VIPER_INLINE float cloud_low_sun(float height) {
    return mix(0.3f, 1.0f, smoothstep(0.1f, 0.75f, height));
}

// --- The march ------------------------------------------------------------------------------
struct CloudQuality {
    float step;       // length of the steps in cloud, over the finest
    float growth;     // how much longer they get per metre of depth
    int sun_samples;  // on the way to the sun, before the stored depth takes over
    float sun_reach;  // how far they reach (m)
    int detail;       // CLOUD_DETAIL_*
    int sun_detail;   // the same on the way to the sun
    float calm;  // 1: edges and light no finer than the march pixels, so that a frame on its own is
                 // calm. 0: as they are
};

struct CloudMarch {
    vec3 light;           // scattered to the eye
    float transmittance;  // of what lies behind
    float distance;       // m, the middle of what is seen of the cloud; 0 without cloud
    float farthest;       // m, where the last of it ends that shows
};

VIPER_INLINE vec3 cloud_lit(vec3 at, vec2 map, float base, float footprint, float soft,
                            float crease, vec3 sunlight, CloudLight light, CloudQuality q) {
    float tau = 0.0f;
    float gone = 0.0f;
    // Each step to the sun is longer than the last by this factor.
    float grow = 3.0f;
    float part = q.sun_reach * (grow - 1.0f) / (pow(grow, float(q.sun_samples)) - 1.0f + 1e-6f);
    for (int i = 0; i < q.sun_samples; ++i) {
        vec3 to = at + light.to_sun * (gone + 0.5f * part);
        tau += cloud_point(to, map, base, max(footprint, 0.5f * part), soft, q.sun_detail).density *
               part;
        gone += part;
        part *= grow;
    }
    tau = tau * CLOUD_EXTINCTION + cloud_sun_depth(at + light.to_sun * gone);
    vec2 open = cloud_openness(at);
    // A low sun spreads its light thinly over the flat top of wide cloud, though not over a side
    // that faces it. Such a top sees no ground.
    float spread =
        mix(1.0f, cloud_low_sun(light.to_sun.z), clamp(1.0f - 5.0f * open.y, 0.0f, 1.0f));
    // Between two lobes less of the sky is in view.
    float nook = mix(0.7f, 1.2f, sqrt(crease)) * 2.6f * 0.0795774715f;
    // Light that has gone astray inside comes out again everywhere around, between the lobes too:
    // it knows only the depth of the whole cloud above, not that of the lobes.
    float glow =
        CLOUD_GLOW * exp(-light.glow_fade * cloud_sun_depth(at)) * mix(1.25f, 0.8f, crease);
    return sunlight *
               ((cloud_scattered(light.phase, tau) * mix(0.78f, 1.08f, crease) + glow) * spread) +
           (light.from_sky * (1.8f * open.x) + light.from_ground * (0.5f * open.y)) * nook;
}

// Width of the edges of cloud `t` metres away, where a march pixel covers `footprint` (m). The
// heads are so dense that narrower edges would leave outlines finer than the pixels, which shimmer
// when the head turns. Far clouds, only a few pixels high, would lose their shape in edges as wide.
VIPER_CONST float CLOUD_EDGE_PIXELS = 4.0f;
VIPER_CONST float CLOUD_FAR_EDGE_PIXELS = 3.0f;
VIPER_INLINE float cloud_edge(float footprint, float t) {
    return footprint *
           mix(CLOUD_EDGE_PIXELS, CLOUD_FAR_EDGE_PIXELS, smoothstep(10000.0f, 30000.0f, t));
}

// How much of an edge a ray may step over (m). Far away all of it: that lets a ray pass far clouds
// in long steps. Near the eye that would show as shimmer.
VIPER_INLINE float cloud_soft(float footprint, float t) {
    return footprint * mix(1.0f, 3.0f, smoothstep(20000.0f, 60000.0f, t));
}

// The step that brings a ray from `t` to `end` in `left` more looks, if each is longer than the
// last by the same factor (from 1 km on: near the eye they are about equal). As long as there are
// looks to spare it is counted as if there were up to four times as many: most rays never need this
// step.
VIPER_INLINE float cloud_pace(float t, float end, float left, float samples) {
    float from = t + 1000.0f;
    float looks = left * (1.0f + 3.0f * (left - 1.0f) / samples);
    return from * (exp2(log2(max((end + 1000.0f) / from, 1.0f)) / looks) - 1.0f);
}

// The light along a ray is looked at again after this share of the picture; it changes slowly.
VIPER_CONST float CLOUD_SHOWN = 0.07f;
// Cloud of less density than this hardly shades itself.
VIPER_CONST float CLOUD_THIN = 0.08f;
VIPER_CONST float CLOUD_HIDDEN = 0.03f;

// How much longer steps may be in and near cloud with soft edges: one that dissolves, and the haze
// a base begins with.
VIPER_INLINE float cloud_ease(float solid, float above) {
    return mix(2.0f, 1.0f, smoothstep(0.3f, 0.8f, solid)) +
           2.0f * (1.0f - smoothstep(0.6f * CLOUD_FUZZ_M, 1.4f * CLOUD_FUZZ_M, above));
}

// The least step outside of cloud, `t` metres away. It may step over something: a thin tip where
// edges are sharp, more where they are wide.
VIPER_INLINE float cloud_least(float t, float finest, float soft, float footprint, float pace) {
    return max(4.0f * finest + 0.002f * t + soft - footprint, pace);
}

// From `start` to `end` metres along the ray, looking at most `samples` times. The time the GPU
// takes hangs on the ray that looks most often, not on the mean.
VIPER_INLINE CloudMarch march_clouds(CloudRay ray, CloudLight light, CloudQuality q, float base,
                                     float thickness, float start, float end, int samples) {
    vec3 dark = {0.0f, 0.0f, 0.0f};
    CloudMarch seen = {dark, 1.0f, 0.0f, 0.0f};
    float level = max(sqrt(max(1.0f - ray.climb * ray.climb, 0.0f)), 0.05f);
    float eighth = cloud_eighth(ray.along);
    float t = start;
    bool in_cloud = false;
    float ease = 1.0f;  // cloud_ease at the last look
    // Outside: the last point known to be, and how far inside a cloud the nearest found point is.
    float before = start;
    float before_inside = -1.0f;
    float after = -1.0f;
    // Inside: the last sample.
    float here_inside = 0.0f;
    float here_sigma = 0.0f;
    vec3 here_light = dark;
    bool unlit = true;   // here_light is not known
    float shown = 0.0f;  // how much of the picture was added since the light was last looked at
    vec3 sunlight = dark;
    float opacity = 0.0f;
    for (int left = samples; left > 0 && t < end; --left) {
        float pace = cloud_pace(t, end, float(left), float(samples));
        float finest = clamp(0.0016f * t, 4.0f, 12.0f);
        if (!in_cloud) {
            vec3 at = cloud_ray_at(ray, t);
            float footprint = ray.spread * t;
            float soft = mix(footprint, cloud_soft(footprint, t), q.calm);
            float edge = mix(footprint, cloud_edge(footprint, t), q.calm);
            float lane = 0.0f;  // not asked for between two points around an edge
            if (after < 0.0f) {
                lane = cloud_lane(at, base, thickness, eighth, ray.climb, level) -
                       cloud_edge_begins(edge) / level;
                if (lane > max(100.0f, cloud_least(t, finest, soft, footprint, pace))) {
                    before = t;
                    before_inside = -lane;
                    t += lane;
                    continue;
                }
            }
            vec2 map = cloud_map(at);
            CloudPoint c = cloud_point(at, map, base, max(footprint, finest), edge, q.detail);
            ease = cloud_ease(map.y, at.z - base);
            float least = cloud_least(t, ease * finest, soft, footprint, pace);
            if (c.inside <= 0.0f) {
                before = t;
                before_inside = c.inside;
                if (after < 0.0f) {
                    t += max(max(max(c.clear, lane), -c.inside) +
                                 max(smoothstep(5000.0f, 25000.0f, t), ease - 1.0f) * least,
                             least);
                    continue;
                }
            } else if (t <= start) {
                in_cloud = true;
                here_inside = c.inside;
                here_sigma = CLOUD_EXTINCTION * c.density;
                sunlight = cloud_sunlight(t);
                continue;
            } else {
                after = t;
                here_inside = c.inside;
            }
            // Between a point outside and one inside: on a straight line it begins `back` before
            // the one inside.
            float gap = after - before;
            float back = gap * here_inside / (here_inside - before_inside);
            float close = 1.0f + max(max(0.5f * finest, 0.25f * soft), 0.1f * pace);
            if (gap < close || max(here_inside, back) < close) {
                in_cloud = true;
                t = after - back;
                after = -1.0f;
                here_inside = 0.0f;
                here_sigma = 0.0f;
                sunlight = cloud_sunlight(t);
                unlit = true;
            } else {
                t = after - clamp(back, 0.1f * gap, 0.9f * gap);
            }
            continue;
        }
        float stride = max(max(ease * q.step * finest, ray.spread * t) *
                               (1.0f + q.growth * max(here_inside, 0.0f)) *
                               // Behind what already hides most of it less is seen.
                               mix(2.0f, 1.0f, smoothstep(0.1f, 0.5f, seen.transmittance)),
                           0.5f * pace);
        float next_t = min(t + stride, end);
        vec3 at = cloud_ray_at(ray, next_t);
        vec2 map = cloud_map(at);
        ease = cloud_ease(map.y, at.z - base);
        float footprint = ray.spread * next_t;
        float edge = mix(footprint, cloud_edge(footprint, next_t), q.calm);
        int detail = seen.transmittance < 0.3f ? min(q.detail, CLOUD_DETAIL_FINE) : q.detail;
        CloudPoint c = cloud_point(at, map, base, max(footprint, 0.35f * stride), edge, detail);
        // Light has to get about two march pixels into a cloud, or the edges of far ones are finer
        // than the pixels and shimmer when the head turns.
        float sigma = CLOUD_EXTINCTION * c.density;
        sigma = sigma / (1.0f + 2.0f * q.calm * sigma * footprint);
        vec3 next_light = here_light;
        float share = 1.0f;
        if (unlit || (c.density > 0.0f && shown > CLOUD_SHOWN)) {
            CloudQuality seen_through = q;
            if (c.density < CLOUD_THIN) {
                seen_through.sun_samples = 0;  // the depth further up is all that counts
            }
            next_light =
                cloud_lit(at, map, base, footprint, edge, c.crease, sunlight, light, seen_through);
            shown = 0.0f;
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
        shown += weight;
        if (weight > 0.002f) {
            seen.farthest = next_t;
        }
        seen.transmittance *= through;
        if (seen.transmittance < CLOUD_HIDDEN) {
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
            // On from here at once: another look at the same place would say no more.
            t += max(max(c.clear, -c.inside),
                     cloud_least(t, ease * finest, cloud_soft(footprint, t), footprint, pace));
        }
    }
    if (opacity > 0.0f) {
        seen.distance = seen.distance / opacity;
    }
    return seen;
}

// --- The skirt ------------------------------------------------------------------------------
// The thin ragged layer that the clouds stand in, at the height of their bases: air that is moist
// enough around them, and nothing far from them.
VIPER_CONST float SKIRT_BELOW_M = 30.0f;  // below the base
VIPER_CONST float SKIRT_THICK_M = 210.0f;
VIPER_CONST float SKIRT_EXTINCTION = 0.0085f;
VIPER_CONST int SKIRT_LOOKS = 6;

// Density 0..1, `up` (0..1) of the way through it. `footprint` (m): what the look stands for.
VIPER_INLINE float skirt_density(vec3 at, float up, float near, float footprint) {
    float times = VIPER_CLOUDS_MAP_M / 2700.0f;
    times = 5.0f * floor(times / 5.0f + 0.5f);
    float per_m = times / VIPER_CLOUDS_MAP_M;
    vec3 q = {(0.8f * at.x + 0.6f * at.y) * per_m, (0.8f * at.y - 0.6f * at.x) * 1.4f * per_m,
              at.z * per_m};
    vec2 broad = cloud_detail(q, max(cloud_lod(footprint, 0.5f / per_m), 1.0f));
    q = q * 4.0f;
    q.z += 0.37f;
    vec2 fine = cloud_detail(q, max(cloud_lod(footprint, 0.125f / per_m), 0.5f));
    float ragged = 1.5f * (broad.x - CLOUD_DETAIL_MEAN.x) + 0.9f * (broad.y - CLOUD_DETAIL_MEAN.y) +
                   0.6f * (fine.x - CLOUD_DETAIL_MEAN.x) + 0.5f * (fine.y - CLOUD_DETAIL_MEAN.y);
    float thick = smoothstep(0.35f, 1.15f, near + ragged);
    // The thinner, the flatter.
    return thick * smoothstep(0.0f, 0.3f, up + 0.3f * ragged) *
           (1.0f - smoothstep(0.35f * thick, 0.35f + 0.65f * thick, up));
}

// From `start` to `end` metres along the ray, both in its shell.
VIPER_INLINE CloudMarch march_skirt(CloudRay ray, CloudLight light, CloudQuality q, float base,
                                    float start, float end) {
    vec3 dark = {0.0f, 0.0f, 0.0f};
    CloudMarch seen = {dark, 1.0f, 0.0f, 0.0f};
    q.sun_samples = 0;
    float way = end - start;
    float power = 1.0f + min(way / (12.0f * SKIRT_THICK_M), 1.5f);
    float opacity = 0.0f;
    float gone = 0.0f;
    for (int i = 0; i < SKIRT_LOOKS; ++i) {
        float next = way * pow((float(i) + 1.0f) / float(SKIRT_LOOKS), power);
        float part = next - gone;
        float t = start + 0.5f * (gone + next);
        gone = next;
        // Looks further apart than the clouds are wide would be a matter of luck.
        float share = 1.0f - smoothstep(600.0f, 1900.0f, part);
        vec3 at = cloud_ray_at(ray, t);
        float near = cloud_near(at);
        if (share <= 0.0f || near <= 0.0f) {
            continue;
        }
        float up = clamp((at.z - base + SKIRT_BELOW_M) / SKIRT_THICK_M, 0.0f, 1.0f);
        float footprint = max(ray.spread * t, 0.2f * part);
        float density = share * skirt_density(at, up, near, footprint);
        if (density <= 0.0f) {
            continue;
        }
        vec2 map = {0.0f, 0.0f};
        vec3 lit =
            cloud_lit(at, map, base, footprint, footprint, 0.5f, cloud_sunlight(t), light, q);
        float weight = seen.transmittance * (1.0f - exp(-SKIRT_EXTINCTION * density * part));
        seen.light = seen.light + lit * weight;
        seen.distance += weight * t;
        opacity += weight;
        seen.transmittance -= weight;
        seen.farthest = t;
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
