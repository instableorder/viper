// The hidden-area mask's projection, shared by eye_mask.vert and the C++ side
// (which unit-tests it).
#ifndef VIPER_EYE_MASK_H
#define VIPER_EYE_MASK_H

#include "shared.h"

#ifdef __cplusplus
namespace viper::render::gpu {
#define VIPER_INLINE inline
#else
#define VIPER_INLINE
#endif

// `tangent` lies on the z = -1 plane of the eye's view space (x right, y up);
// `fov` is ViewData.fov. Vulkan's clip y points down.
VIPER_INLINE vec2 eye_mask_ndc(vec4 fov, vec2 tangent) {
    vec2 ndc = {(2.0f * tangent.x - (fov.y - fov.x)) / (fov.x + fov.y),
                (-2.0f * tangent.y - (fov.w - fov.z)) / (fov.z + fov.w)};
    return ndc;
}

#ifdef __cplusplus
}  // namespace viper::render::gpu
#endif

#endif
