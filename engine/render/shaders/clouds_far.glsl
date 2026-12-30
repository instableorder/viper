// The far view: cumulus beyond VIPER_CLOUDS_FAR_M, marched once for all eyes into an image that keeps
// its direction in the world while the head turns. One in nine of its pixels is marched in each frame
// (clouds_far.frag), the others are found where they were in the last one (clouds_far_keep.frag).
// The veils of ice over the eye are in it, behind all clouds. The eyes lay it behind their own near clouds
// (clouds_upsample.frag). It is even in angle along each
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

// The same for the picture of near clouds that both eyes of a headset share (clouds_shared.frag). It turns with the head and holds just
// what they see, so the place of a direction (ECEF) is only asked for one of those.
vec3 shared_ray(vec2 place) {
    return normalize(mat3(far.shared_axes) * vec3(tan(mix(far.shared_edges.xy, far.shared_edges.zw, place)), 1.0));
}
vec2 shared_place(vec3 dir) {
    vec3 d = dir * mat3(far.shared_axes);
    return (atan(d.xy / d.z) - far.shared_edges.xy) / (far.shared_edges.zw - far.shared_edges.xy);
}

// The place in the image of a direction in the view's axes; z 0 if it is behind.
vec3 far_place(vec3 d, float half_angle) {
    return d.z > 0.0 ? vec3(0.5 * atan(d.xy / d.z) / half_angle + 0.5, 1.0) : vec3(0.0);
}

#endif
