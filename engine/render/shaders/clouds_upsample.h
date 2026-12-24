// Which march pixels a pixel takes its cloud from, shared by clouds_upsample.frag and the unit
// tests. A march pixel saw the cloud up to the distance it stopped at, the nearest surface in its
// footprint, so it fits only pixels whose own surface is about as far.
#ifndef VIPER_CLOUDS_UPSAMPLE_H
#define VIPER_CLOUDS_UPSAMPLE_H

#include "clouds_shape.h"

#ifdef __cplusplus
namespace viper::render::gpu {
using std::exp;
#endif

// How well a march pixel that stopped at `stopped` metres fits a pixel whose surface is `here`
// metres away: 1 the same distance, 0 not at all.
VIPER_INLINE float distance_fit(float stopped, float here) {
    float apart = max(stopped - here, here - stopped);
    return exp(-apart / (0.1f * here + 5.0f));
}

// Weight of one of the four march pixels around the pixel. If the largest of the four is under
// MARCH_NONE_FITS, none fits: the nearest always has a bilinear weight of 0.25 or more.
VIPER_CONST float MARCH_NONE_FITS = 0.01f;
VIPER_INLINE float near_march_weight(float bilinear, float stopped, float here) {
    return bilinear * (0.001f + distance_fit(stopped, here));
}

// Weight in the 4 x 4 march pixels around, `x` and `y` march pixels away, when none of the four
// fits: the gap beside a ridge or a cockpit edge, where all four stopped at the edge. Without any
// that fits here either, cloud in front of a nearer surface is still in front of this pixel. One
// that stopped farther on may have seen cloud behind this pixel's surface: that is never taken.
VIPER_INLINE float wide_march_weight(float x, float y, float stopped, float here) {
    float fit = distance_fit(stopped, here);
    if (fit < 0.05f) {
        fit = stopped < here ? 0.001f : 0.0f;
    }
    return fit / (0.1f + x * x + y * y);
}

#ifdef __cplusplus
}  // namespace viper::render::gpu
#endif

#endif
