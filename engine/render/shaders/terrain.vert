#version 460
#extension GL_GOOGLE_include_directive : require
// Terrain node: 65 x 65 posts plus skirts, positions relative to the node's
// origin; the push constant moves the origin relative to the eye.
#include "common.glsl"

layout(location = 0) in vec3 in_pos;
layout(location = 1) in vec4 in_normal;  // snorm8, ECEF
layout(location = 2) in vec2 in_uv;      // unorm16

layout(push_constant) uniform Push {
    vec4 origin;  // xyz node origin relative to the reference eye (m), w texture layer
} pc;

layout(location = 0) out vec3 out_rel;
layout(location = 1) out vec3 out_normal;
layout(location = 2) out vec2 out_uv;
layout(location = 3) flat out float out_layer;

void main() {
    vec3 rel = in_pos + pc.origin.xyz;
    out_rel = rel;
    out_normal = in_normal.xyz;
    out_uv = in_uv;
    out_layer = pc.origin.w;
    gl_Position = frame.views[gl_ViewIndex].view_proj * vec4(rel, 1.0);
}
