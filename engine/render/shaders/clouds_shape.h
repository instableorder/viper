// The cloud layer's shape, shared by the cloud shaders and the unit tests, which run these
// functions on the CPU: where a ray is inside the layer, and how dense the cloud is at a point.
// No textures or uniforms here: the includer defines cloud_noise.
#ifndef VIPER_CLOUDS_SHAPE_H
#define VIPER_CLOUDS_SHAPE_H

#include "shared.h"

#ifdef __cplusplus
#include <algorithm>
#include <cmath>

namespace viper::render::gpu {
#define VIPER_INLINE inline
#define VIPER_CONST inline constexpr
using vec3 = float3;
using std::clamp;
using std::max;
using std::min;
using std::sqrt;
inline float smoothstep(float edge0, float edge1, float x) {
    const float t = clamp((x - edge0) / (edge1 - edge0), 0.0f, 1.0f);
    return t * t * (3.0f - 2.0f * t);
}
#else
#define VIPER_INLINE
#define VIPER_CONST const
#endif

// The noise volume (clouds::bake_noise), `q` in tiles, repeating.
vec4 cloud_noise(vec3 q);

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

// Signed density at `q` (noise tiles), at the share `hf` of the layer's height: 0..1 in cloud;
// below 0 outside it, the further below the emptier the air, which tells the march how far it may
// step. `cover_offset` is clouds::cover_offset of the coverage asked for.
VIPER_INLINE float cloud_body(vec3 q, float hf, float cover_offset) {
    // Coverage varies over tens of kilometres: the lumps channel read at a fraction of the
    // frequency. No lower limit: held at 0 the densest noise would stay cloud in a clear sky.
    vec3 weather_shift = {0.31f, 0.31f, 0.31f};
    float weather = cloud_noise(q * 0.125f + weather_shift).y;
    float cover = min(cover_offset + (weather - 0.4f) * 1.5f, 1.0f);
    float threshold = (1.0f - cover) * 0.85f;
    float profile = smoothstep(0.0f, 0.12f, hf) * (1.0f - smoothstep(0.55f, 1.0f, hf));
    // The body noise is at most 1, so here it is no cloud whatever it is: spare the fetch.
    float body = threshold >= profile ? 1.0f : cloud_noise(q).x;
    return min((body * profile - threshold) * 2.5f, 1.0f);
}

// What the detail takes from the density, about, where it is not looked up: outside the cloud, and
// on the way to the sun.
VIPER_CONST float CLOUD_MEAN_BITE = 0.15f;

// Wisps and billows eat the edges, more where the cloud is thin. `body` is cloud_body at `q`.
VIPER_INLINE float cloud_detail(vec3 q, float body) {
    if (body <= 0.0f) {
        return body - CLOUD_MEAN_BITE;
    }
    vec4 n = cloud_noise(q * 4.0f);
    float wisps = n.y * 0.5f + n.z * 0.3f + n.w * 0.2f;
    return body - (1.0f - wisps) * 0.35f * (1.0f - 0.5f * body);
}

#ifdef __cplusplus
}  // namespace viper::render::gpu
#endif

#endif
