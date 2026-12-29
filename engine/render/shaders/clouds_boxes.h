// The clouds around the aircraft (src/clouds_around.hpp) lie in boxes, one in the other. Each is
// twice as wide as the one in it and its voxels are, too: what is farther away is stored more
// coarsely, and looks equally fine. One volume holds them all, one over the other. Along the ground
// each repeats after its own width: what is left behind is overwritten by what comes. For the
// shaders and the CPU alike.
#ifndef VIPER_CLOUDS_BOXES_H
#define VIPER_CLOUDS_BOXES_H

#include "shared.h"

#ifdef __cplusplus
#include <algorithm>
#include <cmath>

namespace viper::render::gpu {
#define VIPER_BOX_INLINE inline
using std::ceil;
using std::clamp;
using std::log2;
using std::max;
using std::min;
#else
#define VIPER_BOX_INLINE
#endif

// How wide a box is (m), and a voxel of it.
VIPER_BOX_INLINE float box_wide(int box) {
    return VIPER_BOX_WIDE_M * float(1 << box);
}
VIPER_BOX_INLINE float box_voxel(int box) {
    return box_wide(box) / float(VIPER_BOX_SIZE);
}

// Its layers in the volume of the field, and which is the first. Far clouds are seen so flat that a
// few do.
VIPER_BOX_INLINE int box_layers(int box) {
    return box < 2 ? 160 : box < 3 ? 80 : 40;
}
VIPER_BOX_INLINE int box_first(int box) {
    return box < 3 ? 160 * box : 280 + 40 * box;
}
// The same in the volumes of light.
VIPER_BOX_INLINE int box_light_layers(int box) {
    return box < 2 ? 80 : 40;
}
VIPER_BOX_INLINE int box_light_first(int box) {
    return box < 2 ? 80 * box : 80 + 40 * box;
}

// The finest box that is used `far` metres from the middle, along the axis along which it is
// farther.
VIPER_BOX_INLINE int box_of(float far) {
    float over = max(far / (VIPER_BOX_USED * VIPER_BOX_WIDE_M), 1.0f);
    return clamp(int(ceil(log2(over))), 0, VIPER_BOXES - 1);
}
// Up to here (m) there is nothing in it of the next one. From there on the two are blended, or what
// a cloud looks like would jump at a line.
VIPER_BOX_INLINE float box_alone(int box) {
    return 0.86f * VIPER_BOX_USED * box_wide(box);
}
// How much of the next one there is in it, 0..1.
VIPER_BOX_INLINE float box_next(int box, float far) {
    float share = far / (VIPER_BOX_USED * box_wide(box));
    float t = clamp((share - 0.86f) / 0.14f, 0.0f, 1.0f);
    return box < VIPER_BOXES - 1 ? t * t * (3.0f - 2.0f * t) : 0.0f;
}

// No two groups of clouds begin at quite the same height (uneven_base in clouds_low_shapes.glsl).
// The share of that where they begin `base` metres over the ground: low air is alike far and wide.
VIPER_BOX_INLINE float box_uneven(float base) {
    return clamp(base / 1500.0f, 0.15f, 1.0f);
}
// By how much (m) that brings them down or up at most.
#define VIPER_BOX_UNEVEN_DOWN 180.0f
#define VIPER_BOX_UNEVEN_UP 225.0f

#ifdef __cplusplus
}  // namespace viper::render::gpu
#endif

#undef VIPER_BOX_INLINE
#endif
