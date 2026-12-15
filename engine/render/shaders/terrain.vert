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
    vec4 shadow;  // sharp mode: node's corner and size in the shadow height field (uv)
    vec4 sun;     // sharp mode: sun step (uv per m), tan of its elevation, w 1 = sharp
} pc;

layout(location = 0) out vec3 out_rel;
layout(location = 1) out vec3 out_normal;
layout(location = 2) out vec2 out_uv;
layout(location = 3) flat out float out_layer;
layout(location = 4) out vec2 out_shadow_uv;

void main() {
    vec3 rel = in_pos + pc.origin.xyz;
    out_rel = rel;
    out_normal = in_normal.xyz;
    out_uv = in_uv;
    out_layer = pc.origin.w;
    out_shadow_uv = pc.shadow.xy + in_uv * pc.shadow.zw;
    gl_Position = frame.views[gl_ViewIndex].view_proj * vec4(rel, 1.0);
}
