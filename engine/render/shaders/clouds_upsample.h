// Which march pixels a pixel takes its cloud from, shared by clouds_smooth.frag,
// clouds_upsample.frag and the unit tests. A march pixel saw the cloud up to the distance it
// stopped at, the nearest surface in its footprint, so it fits only pixels whose own surface is
// about as far.
#ifndef VIPER_CLOUDS_UPSAMPLE_H
#define VIPER_CLOUDS_UPSAMPLE_H

#include "clouds_shape.h"

#ifdef __cplusplus
namespace viper::render::gpu {
using std::atan;
using std::exp;
using std::tan;
#endif

// An image that is even in tangents spends more than twice as many pixels on a degree at the rim of
// a headset's wide view as in its middle, and the lenses show less there. The march image is even
// in angle instead, along each axis. `low` and `high`: the axis' ends as tangents, -left and right.
// Place on the axis, -1..1, of the march image to that of the eye's image.
VIPER_INLINE float march_to_ndc(float at, float low, float high) {
    float angle = mix(atan(low), atan(high), 0.5f * at + 0.5f);
    return 2.0f * (tan(angle) - low) / (high - low) - 1.0f;
}

// The inverse.
VIPER_INLINE float ndc_to_march(float at, float low, float high) {
    float angle = atan(mix(low, high, 0.5f * at + 0.5f));
    return 2.0f * (angle - atan(low)) / (atan(high) - atan(low)) - 1.0f;
}

// How well a march pixel that stopped at `stopped` metres fits a pixel whose surface is `here`
// metres away: 1 the same distance, 0 not at all.
VIPER_INLINE float distance_fit(float stopped, float here) {
    float apart = max(stopped - here, here - stopped);
    return exp(-apart / (0.1f * here + 5.0f));
}

// The smoothing: a march pixel mixed with those around it. One ray a pixel leaves far clouds with
// detail as fine as the pixels, which flickers when the head turns.
//
// Weight of a march pixel `x` and `y` pixels away, for cloud `cloud` metres away: 1 2 1 for near
// cloud, about 5 pixels wide for the far one. The outer pixels come in little by little.
VIPER_CONST float SMOOTH_FAR_FROM_M = 6000.0f;
VIPER_INLINE float smooth_weight(float x, float y, float cloud) {
    float outer = max(x * x, y * y) > 1.0f
                      ? smoothstep(SMOOTH_FAR_FROM_M, 1.5f * SMOOTH_FAR_FROM_M, cloud)
                      : 1.0f;
    return outer * exp2(-(x * x + y * y) *
                        mix(1.0f, 0.29f, smoothstep(SMOOTH_FAR_FROM_M, 45000.0f, cloud)));
}

// How well two march pixels fit that stopped at `stopped` and `here` metres and saw cloud as far as
// `stopped_cloud` and `here_cloud` (0: none). If all of it is in front of both surfaces it is the
// same cloud, however far apart they are: the ground under far clouds lies kilometres farther on in
// the next pixel. Cloud behind the nearer surface must not get onto it.
VIPER_INLINE float smooth_fit(float stopped, float stopped_cloud, float here, float here_cloud) {
    if (min(stopped, here) > 1.05f * max(stopped_cloud, here_cloud)) {
        return 1.0f;
    }
    return distance_fit(stopped, here);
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

// Weights of the four samples along an axis at -1, 0, 1 and 2 for a place `f` between the middle
// two: a cubic (Mitchell and Netravali 1988, B = 0). `sharp`: C, 0.5 is Catmull-Rom.
VIPER_INLINE vec4 cubic_weights(float f, float sharp) {
    float f2 = f * f;
    float f3 = f2 * f;
    vec4 w;
    w.x = sharp * (-f3 + 2.0f * f2 - f);
    w.y = (2.0f - sharp) * f3 + (sharp - 3.0f) * f2 + 1.0f;
    w.z = (sharp - 2.0f) * f3 + (3.0f - 2.0f * sharp) * f2 + sharp * f;
    w.w = sharp * (f3 - f2);
    return w;
}

// Share of what clouds_smooth.frag keeps of the last frames for cloud `distance` metres away. Near
// clouds are always this frame's: they pass by too fast to be found again.
VIPER_CONST float KEEP_FROM_M = 4500.0f;
VIPER_CONST float KEEP_ALL_M = 9000.0f;
VIPER_INLINE float keep_share(float distance) {
    return smoothstep(KEEP_FROM_M, KEEP_ALL_M, distance);
}

#ifdef __cplusplus
}  // namespace viper::render::gpu
#endif

#endif
