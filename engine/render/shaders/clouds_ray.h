// What the cloud shaders and the unit tests share, which run these functions on the CPU: where a
// ray is inside the clouds' layer, where that is in the field, light in a cloud, and how a ray
// paces itself. No textures or uniforms here.
#ifndef VIPER_CLOUDS_RAY_H
#define VIPER_CLOUDS_RAY_H

#include "shared.h"

#ifdef __cplusplus
#include <algorithm>
#include <cmath>

namespace viper::render::gpu {
#define VIPER_INLINE inline
#define VIPER_CONST inline constexpr
using vec3 = float3;
using std::clamp;
using std::exp;
using std::exp2;
using std::floor;
using std::log2;
using std::max;
using std::min;
using std::pow;
using std::sqrt;
inline float mix(float a, float b, float t) {
    return a + (b - a) * t;
}
inline float smoothstep(float edge0, float edge1, float x) {
    const float t = clamp((x - edge0) / (edge1 - edge0), 0.0f, 1.0f);
    return t * t * (3.0f - 2.0f * t);
}
#else
#define VIPER_INLINE
#define VIPER_CONST const
#endif

// --- The layer ------------------------------------------------------------------------------
// Roots of t^2 + 2 b t + c = 0 without cancelling: x = near, y = far.
VIPER_INLINE vec2 stable_roots(float b, float c, float s) {
    float q = -(b + (b >= 0.0f ? s : -s));  // the larger root in magnitude
    float r = q != 0.0f ? c / q : q;
    vec2 roots = {min(q, r), max(q, r)};
    return roots;
}

// Where a ray from the eye (height h_eye, up-cosine mu) is first inside the shell between the
// heights base and top around a planet of radius planet_m: x = in, y = out, metres along the ray.
// Never inside: y <= x.
// Only the first piece. A ray from inside or above that leaves through the base and rises into
// the shell again beyond the horizon has a second one, which is not marched: its far clouds are
// missing. From just above the base that piece can start within the march's range.
VIPER_INLINE vec2 shell_first_piece(float planet_m, float h_eye, float mu, float base, float top) {
    vec2 none = {0.0f, 0.0f};
    float centre = planet_m + h_eye;
    float b = centre * mu;
    // |eye|^2 - (planet + height)^2 as a product: no cancellation between two numbers of 4e13.
    float c_top = (h_eye - top) * (centre + planet_m + top);
    float disc_top = b * b - c_top;
    if (disc_top < 0.0f) {
        return none;
    }
    vec2 at_top = stable_roots(b, c_top, sqrt(disc_top));
    vec2 piece = {max(at_top.x, 0.0f), at_top.y};
    if (piece.y <= 0.0f) {
        return none;
    }
    float c_base = (h_eye - base) * (centre + planet_m + base);
    float disc_base = b * b - c_base;
    if (disc_base >= 0.0f) {
        vec2 at_base = stable_roots(b, c_base, sqrt(disc_base));
        if (at_base.x > piece.x) {
            piece.y = min(at_base.x, piece.y);  // down to the base
        } else {
            piece.x = max(at_base.y, piece.x);  // from under the base: in where the ray leaves it
        }
    }
    return piece;
}

// The density may reach this far below the base, and above the layer's thickness.
VIPER_CONST float CLOUD_BELOW_M = 60.0f;
VIPER_CONST float CLOUD_ABOVE_M = 120.0f;

// --- A ray in the field ---------------------------------------------------------------------
// The field is flat and the earth is not. A point of the world is brought straight down to the
// ellipsoid and from there onto the plane that touches it at the field's anchor (clouds.hpp): x
// east and y north on that plane, and its height stays its height. So every point of the world has
// one place in the field, whatever eye looks at it, clouds stand upright everywhere, and they are
// only squeezed, by 0.3 % at 500 km from the anchor.
struct CloudRay {
    vec3 eye;      // the eye in the field, x and y less a whole number of repeats
    vec2 offset;   // the eye from the axis through the anchor, east and north (m)
    vec2 along;    // how far a metre along the ray goes east and north on the plane
    float climb;   // the ray's up-cosine at the eye
    float centre;  // the eye from the planet's middle (m)
    float curve;   // 1 / centre
    float spread;  // width of a march pixel at 1 m
};

VIPER_INLINE vec3 cloud_ray_at(CloudRay ray, float t) {
    // How much farther than the eye it is from the planet's middle: the first terms of a series,
    // right to some centimetres as far as clouds reach. A ray asks for it in every look: with a
    // root and two divisions the march of near clouds takes a twentieth longer.
    float x = t * ray.curve * (2.0f * ray.climb + t * ray.curve);
    float higher = ray.centre * x * (0.5f - 0.125f * x);
    float height = ray.eye.z + higher;
    float down = height * ray.curve * (1.0f - higher * ray.curve);
    vec2 gone = {t * ray.along.x, t * ray.along.y};
    vec3 at = {ray.eye.x + gone.x - down * (ray.offset.x + gone.x),
               ray.eye.y + gone.y - down * (ray.offset.y + gone.y), height};
    return at;
}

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

// --- The march ------------------------------------------------------------------------------
struct CloudMarch {
    vec3 light;           // scattered to the eye
    float transmittance;  // of what lies behind
    float distance;       // m, the middle of what is seen of the cloud; 0 without cloud
    float farthest;       // m, where the last of it ends that shows
};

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
VIPER_CONST float CLOUD_HIDDEN = 0.03f;

#ifdef __cplusplus
}  // namespace viper::render::gpu
#endif

#endif
