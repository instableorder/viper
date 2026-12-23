#version 460
#extension GL_GOOGLE_include_directive : require
// The stress scene's meshes (src/stress_pass.hpp): vertices in the mesh's own
// frame, placed by the instance (scale, yaw about up, position in the scene
// frame), then by the scene's rotation and offset to camera-relative ECEF metres
// (push constants). A unique draw's instance is its firstInstance; an instanced
// draw reads the cull's visible list, and shrinks the instance across the last
// part of the distance limit so the cull never pops one.
#include "common.glsl"

layout(set = 1, binding = 0, std430) readonly buffer Instances {
    StressInstance instances[];
};
layout(set = 1, binding = 2, std430) readonly buffer Cull {
    StressCull cull;
};
layout(set = 1, binding = 5, std430) readonly buffer Visible {
    uint visible[];
};
layout(push_constant) uniform Push {
    StressPush pc;
};

layout(location = 0) in vec3 in_pos;
layout(location = 1) in vec3 in_normal;

layout(location = 0) out vec3 out_rel;  // ECEF metres from the view's reference eye
layout(location = 1) out vec3 out_normal;
layout(location = 2) flat out int out_material;

void main() {
    bool instanced = pc.instanced != 0;
    uint index = instanced ? visible[pc.list_base + gl_InstanceIndex] : uint(gl_InstanceIndex);
    StressInstance s = instances[index];
    float scale = s.position.w;
    float limit = cull.limits.y;
    if (instanced && limit > 0.0 && cull.limits.z > 0.0) {
        float d = length(s.sphere.xyz - cull.eye.xyz);
        scale *= clamp((limit - d) / (cull.limits.z * limit), 0.0, 1.0);
    }
    float c = s.orient.x;
    float sn = s.orient.y;
    vec3 p = in_pos * scale;
    p = vec3(c * p.x - sn * p.y, sn * p.x + c * p.y, p.z) + s.position.xyz;
    vec3 n = vec3(c * in_normal.x - sn * in_normal.y, sn * in_normal.x + c * in_normal.y,
                  in_normal.z);

    mat3 m = transpose(mat3(pc.row0.xyz, pc.row1.xyz, pc.row2.xyz));
    vec3 t = vec3(pc.row0.w, pc.row1.w, pc.row2.w);
    out_rel = m * p + t;
    out_normal = m * n;
    out_material = s.material;
    gl_Position = frame.views[gl_ViewIndex].view_proj * vec4(out_rel, 1.0);
}
