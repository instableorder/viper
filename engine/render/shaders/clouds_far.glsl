// The far view: cumulus beyond VIPER_CLOUDS_FAR_M, marched once for all eyes into an image that keeps
// its direction in the world while the head turns. One in nine of its pixels is marched in each frame
// (clouds_far.frag), the others are found where they were in the last one (clouds_far_keep.frag).
// The eyes lay it behind their own near clouds (clouds_upsample.frag). It is even in angle along each
// axis, like the march image of a headset.
#ifndef VIPER_CLOUDS_FAR_GLSL
#define VIPER_CLOUDS_FAR_GLSL

layout(set = 1, binding = 11, std140) uniform FarBlock {
    CloudsFar far;
};

// The direction (ECEF) of a place in the image, 0..1.
vec3 far_ray(vec2 place) {
    return normalize(mat3(far.axes) * vec3(tan((2.0 * place - 1.0) * far.shape.x), 1.0));
}

// The place in the image of a direction in the view's axes; z 0 if it is behind.
vec3 far_place(vec3 d, float half_angle) {
    return d.z > 0.0 ? vec3(0.5 * atan(d.xy / d.z) / half_angle + 0.5, 1.0) : vec3(0.0);
}

#endif
