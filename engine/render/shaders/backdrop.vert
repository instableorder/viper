#version 460
#extension GL_GOOGLE_include_directive : require
// The backdrop around the theatre (TerrainRenderer::draw_backdrop): vertices
// relative to its origin; the push constant moves the origin relative to the
// eye, its w is the material (backdrop.frag).
#include "common.glsl"

layout(location = 0) in vec3 in_pos;
layout(location = 1) in vec4 in_normal;  // snorm8, ECEF
layout(location = 2) in vec2 in_uv;      // unorm16

layout(push_constant) uniform PushBlock {
    TerrainPush pc;
};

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
