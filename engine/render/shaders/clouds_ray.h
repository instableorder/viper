// Light in a cloud and the march along one ray, shared by the cloud shaders and the unit tests,
// which run these functions on the CPU. No textures or uniforms here: the includer defines what a
// ray meets (ray_density, ray_sun_density, ray_light).
#ifndef VIPER_CLOUDS_RAY_H
#define VIPER_CLOUDS_RAY_H

#include "clouds_shape.h"

#ifdef __cplusplus
namespace viper::render::gpu {
using std::exp;
using std::pow;
#endif

// The includer's. Signed density (clouds_shape.h) `t` metres along the ray, and `s` metres towards
// the sun from there.
float ray_density(float t);
float ray_sun_density(float t, float s);
// The light scattered to the eye `t` metres along the ray, where the density is `density`, for a
// cloud that hides everything behind it.
vec3 ray_light(float t, float density);

VIPER_CONST float CLOUD_EXTINCTION = 0.04f;  // of density 1, per metre

// --- Light ---------------------------------------------------------------------------------------
// Optical depth towards the sun from `t` metres along the ray: three samples, each for three times
// the length of the one before, 1,040 m in all.
VIPER_INLINE float sun_optical_depth(float t) {
    float sum = 0.0f;
    float at = 0.0f;
    float part = 80.0f;
    for (int i = 0; i < 3; ++i) {
        sum += max(ray_sun_density(t, at + 0.5f * part), 0.0f) * part;
        at += part;
        part *= 3.0f;
    }
    return sum * CLOUD_EXTINCTION;
}

VIPER_INLINE float henyey_greenstein(float g, float c) {
    float g2 = g * g;
    return (1.0f - g2) / (12.5663706f * pow(max(1.0f + g2 - 2.0f * g * c, 1e-4f), 1.5f));
}

// Sunlight scattered once: a forward lobe, which is the bright rim towards the sun, and a back
// lobe. `c` is the cosine between the ray and the sun, so a ray needs it only once.
VIPER_INLINE float cloud_phase(float c) {
    return 0.75f * henyey_greenstein(0.8f, c) + 0.25f * henyey_greenstein(-0.3f, c);
}

// Share of the sun's illuminance that a point in the cloud scatters towards the eye. `phase` is for
// light scattered once, `tau` the optical depth to the sun.
// Most light in a cloud has been scattered many times. It comes from everywhere, so it needs no
// phase, and it fades far more slowly than direct light: as 1 / depth, not exponentially, which is
// why a base is grey and not black. It builds up only with much cloud around, and the density
// stands for that: thin cloud and wisps are never dense. The three numbers are chosen
// for the look the unit test holds: sunlit tops at about 70 % of white, sides and bases clearly
// darker.
VIPER_INLINE float cloud_sunlight(float phase, float density, float tau) {
    float squared = density * density;
    float built_up = squared / (squared + 0.0144f);  // half at density 0.12
    return phase * exp(-tau) + 0.295f * built_up / (1.0f + 0.8f * tau);
}

// Radiance scattered from the sky above and the ground below, given their irradiance, at the share
// `hf` of the layer's height.
VIPER_INLINE vec3 cloud_ambient(vec3 ground, vec3 sky, float hf) {
    float above = 0.5f + 0.5f * hf;
    return (ground * (1.0f - above) + sky * above) * ((0.6f + 0.4f * hf) * 0.318309886f);
}

// --- The march -----------------------------------------------------------------------------------
struct CloudMarch {
    vec3 light;           // scattered to the eye
    float transmittance;  // of what lies behind
    float distance;       // m, the middle of what is seen of the cloud; 0 without cloud
};

VIPER_CONST float CLOUD_FIRST_STEP = 30.0f;  // m, the first one inside a cloud

// From `start` to `end` metres along the ray, taking at most `samples` densities. `climb` is the
// ray's up-cosine; `offset`, 0.5 to 1.5, scales the steps a stretch begins with (1: as they are).
//
// Outside cloud the steps are long, by how empty the air is. One that lands in cloud goes back to
// where the cloud begins, so the short steps inside always start at the edge: the edge decides
// where a pixel's samples are, not the eye. That keeps its brightness still from frame to frame,
// and smooth from pixel to pixel.
VIPER_INLINE CloudMarch march_clouds(float start, float end, float climb, int samples,
                                     float offset) {
    vec3 dark = {0.0f, 0.0f, 0.0f};
    CloudMarch seen = {dark, 1.0f, 0.0f};
    float steepness = max(climb, -climb);
    float t = start;
    float here = ray_density(t);
    vec3 light_here = dark;
    if (here > 0.0f) {
        light_here = ray_light(t, here);  // the eye is in cloud
    }
    bool in_cloud = here > 0.0f;
    float cloud_at = start;  // the farthest point found to be in cloud
    float inside_step = CLOUD_FIRST_STEP * offset;
    float search_scale = offset;
    float back_to = end - start;  // the longest step after one that went too far
    float opacity = 0.0f;
    for (int left = samples - 1; left > 0 && t < end; --left) {
        // Never shorter than what lets the samples left reach the end, with steps that lengthen
        // evenly.
        float shortest = (end - t) / (float(left) * float(left));
        float stride = inside_step;
        if (!in_cloud) {
            // How fast the density mostly rises on the way: by 1 in 1,200 m through the noise, by
            // far more up or down through the layer's edges. Where it rises faster a thin cloud can
            // be missed. At least 30 m, and more far away, or a ray
            // that grazes a cloud would hardly move on.
            float slope = 1.0f / 1200.0f + steepness / 100.0f;
            float least = 30.0f + 0.005f * t;
            float most = 600.0f + 0.05f * t;
            stride = min(clamp(-here / slope, least, most) * search_scale, back_to);
        }
        stride = max(stride, shortest);
        float next_t = min(t + stride, end);
        float next = ray_density(next_t);
        search_scale = 1.0f;
        back_to = end - start;
        if (!in_cloud) {
            if (next <= 0.0f) {
                t = next_t;
                here = next;
                continue;
            }
            // Straight between the two densities the cloud begins `edge` metres on. Look again
            // from there unless that is as good as known.
            float edge = (next_t - t) * here / (here - next);
            if (next > 0.02f && stride > 1.01f * max(CLOUD_FIRST_STEP, shortest)) {
                back_to = max(edge, CLOUD_FIRST_STEP);
                continue;
            }
            t += edge;
            here = 0.0f;
            in_cloud = true;
            inside_step = CLOUD_FIRST_STEP * offset;
            cloud_at = next_t;
            if (left > 1) {
                continue;
            }
        }

        // The density runs straight from `here` to `next`; below 0 it is no cloud.
        float to = max(next, 0.0f);
        float share = next < 0.0f ? here / (here - next) : 1.0f;
        float tau = CLOUD_EXTINCTION * 0.5f * (here + to) * share * (next_t - t);
        vec3 light_next = light_here;
        if (next > 0.0f) {
            light_next = ray_light(next_t, next);
        }
        vec3 light = light_next;
        if (here > 0.0f) {
            light = (light_here + light_next) * 0.5f;
        }
        float through = exp(-tau);
        float weight = seen.transmittance * (1.0f - through);
        seen.light = seen.light + light * weight;
        seen.distance += weight * 0.5f * (t + next_t);
        opacity += weight;
        seen.transmittance *= through;
        if (seen.transmittance < 0.01f) {
            seen.transmittance = 0.0f;
            break;
        }
        // Lengthen towards an optical depth of 1 a step, no longer than the shape allows.
        float full =
            clamp(1.0f / (CLOUD_EXTINCTION * max(to, 0.001f)), 15.0f, 90.0f + 0.01f * next_t);
        inside_step = min(inside_step * 1.7f, full);
        // On to the cloud that was found, if its edge was put too near.
        in_cloud = next > 0.0f || next_t < cloud_at;
        t = next_t;
        here = in_cloud ? to : next;
        light_here = light_next;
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
