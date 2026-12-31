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
using std::exp;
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

// Where there may be cloud at a place, by the numbers of clouds::Place, in metres over the sky's
// base. Whoever gives a cloud another shape has to say here how far it reaches: no voxel outside is
// looked at, and none is made again there when the weather changes.
struct BoxRange {
    float low;
    float high;
};
// Of less there is none: Place::heaps (low_at in clouds_low_shapes.glsl sees to that) and banks,
#define VIPER_BOX_SHARE_LEAST 0.005f
// and Place::closed and mid_closed.
#define VIPER_BOX_CLOSED_LEAST 0.2f
// Cumulus, a sheet of low heads and flat banks (`sheet`: there is one of these two). `heap` and
// `depth` are clouds::Weather's.
VIPER_BOX_INLINE BoxRange box_low_clouds(float base, float tall, float deep, bool sheet, float heap,
                                         float depth) {
    // The widest cumulus have a radius of 0.48 times 0.46 of `heap`.
    float reach = min(0.2208f * heap * (0.8f + 1.9f * tall), 1.5f * depth);
    if (sheet) {
        reach = max(reach, deep + 200.0f);
    }
    BoxRange range;
    range.low = base - 250.0f - VIPER_BOX_UNEVEN_DOWN * box_uneven(base);
    range.high = base + reach + 300.0f + VIPER_BOX_UNEVEN_UP * box_uneven(base);
    return range;
}
// Middle cloud: sheets and small towers.
VIPER_BOX_INLINE BoxRange box_middle_clouds(float base, float deep) {
    BoxRange range;
    range.low = base - 250.0f;
    range.high = base + deep + 350.0f;
    return range;
}
// So high reach the highest clouds. From here to the top of the boxes all are cut off.
#define VIPER_BOX_CLOUDS_TOP_M 4850.0f
// How deep a cloud is that would be `deep` metres deep and has `room` for so many: what comes near
// that gets lower the higher it is, so that tops do not all end at one height.
VIPER_BOX_INLINE float box_fitted(float deep, float room) {
    float free = 0.6f * room;
    return deep <= free ? deep : room - (room - free) * exp((free - deep) / (room - free));
}
// The same for a cumulus whose base lies at `base`: its lobes, and what bends them, stand out some
// 280 m over how high it is said to be.
VIPER_BOX_INLINE float box_fitted_heap(float tall, float base) {
    return box_fitted(tall, max(VIPER_BOX_CLOUDS_TOP_M - 280.0f - base, 200.0f));
}

#ifdef __cplusplus
}  // namespace viper::render::gpu
#endif

#undef VIPER_BOX_INLINE
#endif
