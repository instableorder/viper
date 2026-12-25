// The two volumes of light over the cloud field, shared by the shaders that fill them
// (clouds_sun.comp, clouds_open.comp) and the unit tests. They repeat with the map, so they stay
// with the clouds whatever the aircraft does.
#ifndef VIPER_CLOUDS_LIGHT_H
#define VIPER_CLOUDS_LIGHT_H

#include "clouds_shape.h"

#ifdef __cplusplus
namespace viper::render::gpu {
using std::cos;
using std::sin;
#endif

// Heights the volumes cover: from a little below the base to a little above the layer.
VIPER_CONST float CLOUD_LIGHT_BELOW_M = 100.0f;
VIPER_CONST float CLOUD_LIGHT_ABOVE_M = 200.0f;

VIPER_INLINE float cloud_light_height(float layer, float layers, float base, float thickness) {
    return base - CLOUD_LIGHT_BELOW_M +
           (thickness + CLOUD_LIGHT_BELOW_M + CLOUD_LIGHT_ABOVE_M) * (layer + 0.5f) / layers;
}

// The inverse, as a share of the volume's height.
VIPER_INLINE float cloud_light_level(float height, float base, float thickness) {
    return (height - base + CLOUD_LIGHT_BELOW_M) /
           (thickness + CLOUD_LIGHT_BELOW_M + CLOUD_LIGHT_ABOVE_M);
}

// Optical depth from `at` on `rise` metres towards the sun, to the layer of the volume above.
VIPER_INLINE float cloud_sun_part(vec3 at, vec3 to_sun, float rise, float base) {
    int parts = clamp(int(rise / 45.0f) + 1, 1, 16);
    float part = rise / float(parts);
    float tau = 0.0f;
    for (int i = 0; i < parts; ++i) {
        tau += cloud_smooth_extinction(at + to_sun * ((float(i) + 0.5f) * part), base);
    }
    return tau * part;
}

// How open a point is to the sky (x) and to the ground (y), 0..1. Light leaks through cloud: what
// comes through a depth tau is 1 / (1 + 0.11 tau), for droplets that scatter mostly forwards.
// `ground_shade`: the depth to the sun above the ground where a way down ends is read there.
VIPER_INLINE float cloud_way_out(vec3 at, vec3 dir, float base, float top) {
    float tau = 0.0f;
    float t = 0.0f;
    for (int i = 0; i < 12 && tau < 60.0f; ++i) {
        float stride = 40.0f + 0.35f * t;
        vec3 p = at + dir * (t + 0.5f * stride);
        if (p.z < base || p.z > top) {
            break;
        }
        tau += cloud_smooth_extinction(p, base) * stride;
        t += stride;
    }
    return 1.0f / (1.0f + 0.11f * tau);
}

VIPER_CONST int CLOUD_WAYS = 9;

// The nine ways up: three steep ones and six flatter ones.
VIPER_INLINE vec3 cloud_way(int i) {
    float flat_part = i < 6 ? 0.87f : 0.4f;
    float turn = float(i) * (i < 6 ? 1.04719755f : 2.0943951f);
    vec3 way = {flat_part * cos(turn), flat_part * sin(turn), i < 6 ? 0.5f : 0.917f};
    return way;
}

// Share of its light that ground under `tau` of cloud towards the sun sends back.
VIPER_INLINE float cloud_ground_lit(float tau) {
    return 0.18f + 0.82f / (1.0f + 0.5f * tau);
}

#ifdef __cplusplus
}  // namespace viper::render::gpu
#endif

#endif
