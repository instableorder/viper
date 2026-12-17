#version 460
#extension GL_GOOGLE_include_directive : require
// Model nodes (src/model_pass.hpp): body-axis vertices placed by the node's
// transform to camera-relative ECEF metres (push constants).
#include "common.glsl"

layout(push_constant) uniform Push {
    ModelPush pc;
};

layout(location = 0) in vec3 in_pos;
layout(location = 1) in vec3 in_normal;
layout(location = 2) in vec2 in_uv;
layout(location = 3) in vec4 in_tangent;

layout(location = 0) out vec3 out_rel;  // ECEF metres from the view's reference eye
layout(location = 1) out vec3 out_normal;
layout(location = 2) out vec2 out_uv;
layout(location = 3) out vec4 out_tangent;

void main() {
    mat3 m = transpose(mat3(pc.row0.xyz, pc.row1.xyz, pc.row2.xyz));
    vec3 t = vec3(pc.row0.w, pc.row1.w, pc.row2.w);
    // Normals by the cofactor matrix (inverse transpose up to scale), so a
    // non-uniform node scale keeps them perpendicular.
    mat3 cof = mat3(cross(m[1], m[2]), cross(m[2], m[0]), cross(m[0], m[1]));
    out_rel = m * in_pos + t;
    out_normal = cof * in_normal;
    out_uv = in_uv;
    out_tangent = vec4(m * in_tangent.xyz, in_tangent.w);
    gl_Position = frame.views[gl_ViewIndex].view_proj * vec4(out_rel, 1.0);
}
