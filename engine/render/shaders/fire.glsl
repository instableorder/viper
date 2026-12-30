// What fire.vert and fire.frag share: the fire, its axes and boxes, and the eye in them.
#ifndef VIPER_FIRE_GLSL
#define VIPER_FIRE_GLSL

#include "common.glsl"
#include "fire_shape.h"

layout(push_constant) uniform PushBlock {
    FirePush pc;
};
layout(set = 1, binding = 1, std430) readonly buffer Fires {
    Fire fires[];
};

// Columns: the fire's axes in ECEF. v * fire_axes() takes a vector into them.
mat3 fire_axes() {
    vec3 along = fires[pc.fire].along.xyz;
    vec3 up = fires[pc.fire].up.xyz;
    return mat3(along, cross(up, along), up);
}

// Columns: the axes of its boxes in the fire's.
mat3 box_axes() {
    vec2 line = fires[pc.fire].line.xy;
    return mat3(vec3(line.x, 0.0, line.y), vec3(0.0, 1.0, 0.0), vec3(-line.y, 0.0, line.x));
}

// Where this view's eye is from the reference eye (ECEF metres), out of its matrix: in a headset
// they are some centimetres apart.
vec3 eye_from_reference(ViewData v) {
    vec4 shift = v.view_proj[3];
    vec4 f = v.fov;
    vec2 aside = 0.5 * (f.xz + f.yw) * shift.xy + 0.5 * (f.yw - f.xz) * shift.w;
    return -(mat3(v.cam_to_ecef) * vec3(aside, shift.w));
}

#endif
