#version 460
#extension GL_GOOGLE_include_directive : require
// Cockpit geometry, in body axes and metres from the design eye.
#include "common.glsl"

layout(location = 0) in vec3 in_pos;
layout(location = 1) in vec3 in_normal;
layout(location = 2) in vec4 in_color;
layout(location = 3) in vec2 in_uv;

layout(location = 0) out vec3 out_normal;
layout(location = 1) out vec4 out_color;
layout(location = 2) out vec3 out_from_eye;  // ECEF axes, metres from the design eye
layout(location = 3) out vec2 out_uv;

void main() {
    out_normal = mat3(frame.body_to_ecef) * in_normal;
    out_color = in_color;
    out_uv = in_uv;
    out_from_eye = mat3(frame.body_to_ecef) * in_pos;
    gl_Position = frame.views[gl_ViewIndex].view_proj * (frame.cockpit * vec4(in_pos, 1.0));
}
