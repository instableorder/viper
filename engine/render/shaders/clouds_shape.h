// The cloud layer's shape, shared by the cloud shaders and the unit tests, which run these
// functions on the CPU: where a ray is inside the layer. No textures or uniforms here.
#ifndef VIPER_CLOUDS_SHAPE_H
#define VIPER_CLOUDS_SHAPE_H

#include "shared.h"

#ifdef __cplusplus
#include <algorithm>
#include <cmath>

namespace viper::render::gpu {
#define VIPER_INLINE inline
using std::max;
using std::min;
using std::sqrt;
#else
#define VIPER_INLINE
#endif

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

#ifdef __cplusplus
}  // namespace viper::render::gpu
#endif

#endif
