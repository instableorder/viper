// The shape of the smoke over a fire on the ground, for its shaders (fire.vert, fire.frag), for
// src/fire_pass.cpp and for the unit tests, which run these functions on the CPU. Metres in the
// fire's own axes: x where the wind blows to, y left of that, z up, the fire at 0.
//
// Smoke rises while the wind carries it along, the farther up the less steeply: its axis is the
// parabola x = bend * z * z. Around that it widens with the way it has come.
#ifndef VIPER_FIRE_SHAPE_H
#define VIPER_FIRE_SHAPE_H

#include "shared.h"

#ifdef __cplusplus
#include <algorithm>
#include <cmath>

namespace viper::render::gpu {
#define VIPER_INLINE inline
#define VIPER_CONST inline constexpr
using vec3 = float3;
using std::log;
using std::max;
using std::min;
using std::pow;
using std::sqrt;
#else
#define VIPER_INLINE
#define VIPER_CONST const
#endif

VIPER_CONST float SMOKE_WIDENS = 0.13f;   // m of radius for each metre of way
VIPER_CONST float SMOKE_SWAYS = 0.045f;   // m aside for each metre of way, at most
VIPER_CONST float SMOKE_RISES = 7.0f;     // m/s along its axis
VIPER_CONST float SMOKE_SWAY_S = 320.0f;  // after which the wind sways as before
VIPER_CONST float SMOKE_BILLOWS = 0.9f;   // radii that billows add to and take from it, both ways
// Beyond so many radii from its axis there is none. Hardly any billow would reach farther, and
// looking for those few takes time along every ray that passes by.
VIPER_CONST float SMOKE_ENDS = 1.0f + 0.4f * SMOKE_BILLOWS;

// Flames, in widths of the fire: none is farther from its middle than this, and none higher.
VIPER_CONST float FLAMES_OUT = 0.9f;
VIPER_CONST float FLAMES_UP = 2.0f;

// Billows are read from a tile of noise that is as wide as so many radii of the smoke, rounded to a
// power of two (m). The tile lies askew in the smoke, by the turn with the rows (2, -1, 2) / 3,
// (2, 2, -1) / 3 and (-1, 2, 2) / 3: so what repeats after a tile does so after three of them along
// the axis, and all sizes together after SMOKE_REPEATS_M.
VIPER_CONST float SMOKE_TILE = 3.2f;
VIPER_CONST float SMOKE_NOISE = 128.0f;   // its voxels along each side
VIPER_CONST float SMOKE_SMALLEST = 1.0f;  // log2 of the radii (m) with a tile of their own
VIPER_CONST float SMOKE_LARGEST = 9.0f;
VIPER_CONST float SMOKE_REPEATS_M = 3.0f * SMOKE_TILE * 512.0f;

VIPER_INLINE float smoke_radius(float width, float way) {
    return 0.5f * width + SMOKE_WIDENS * way;
}

// Way along the axis from the fire up to the height z.
VIPER_INLINE float smoke_way(float bend, float z) {
    float u = max(2.0f * bend * z, 1.0e-3f);
    float root = sqrt(1.0f + u * u);
    return 0.5f * z * (root + log(u + root) / u);
}

// The height of the place on the axis that is closest to (x, z), for z >= 0: the only root over 0
// of a h^3 + b h = z. Newton's method from above, where it cannot miss that.
VIPER_INLINE float smoke_nearest(float bend, float x, float z) {
    float a = 2.0f * bend * bend;
    float b = 1.0f - 2.0f * bend * x;
    float cubic = pow(z / a, 1.0f / 3.0f);  // the root without b
    float h = b > 0.0f ? min(z / b, cubic) : sqrt(-b / a) + cubic;
    for (int i = 0; i < 3; ++i) {
        h = (2.0f * a * h * h * h + z) / max(3.0f * a * h * h + b, 1.0e-6f);
    }
    return h;
}

#ifdef __cplusplus
}  // namespace viper::render::gpu
#endif

#endif
