#version 460
#extension GL_GOOGLE_include_directive : require
// The stress scene's casters into one level of the sun maps (depth only; the
// projection's CPU reference is sun_clip in stress_shadow.cpp). Placed as
// stress.vert places them, but never sunk or shrunk by the distance to the
// eye: a map may outlive the eye position it was drawn from. In a block that casts, a
// building too low for this level does not.
#include "common.glsl"

layout(set = 1, binding = 0, std430) readonly buffer Instances {
    StressInstance instances[];
};
layout(set = 1, binding = 5, std430) readonly buffer Visible {
    uint visible[];
};
layout(push_constant) uniform Push {
    SunMapPush pc;
};

layout(location = 0) in vec3 in_pos;
layout(location = 2) in uint in_instance;  // in a block

void main() {
    bool instanced = pc.instanced != 0;
    uint index = instanced ? visible[pc.list_base + gl_InstanceIndex] : in_instance;
    StressInstance s = instances[index];
    float c = s.orient.x;
    float sn = s.orient.y;
    vec3 p = in_pos * s.position.w;
    p = vec3(c * p.x - sn * p.y, sn * p.x + c * p.y, p.z) + s.position.xyz;
    vec2 u = p.xy - pc.box.xy - p.z * pc.sun.xy;
    bool casts = instanced || s.height >= pc.box.w;
    gl_Position = casts ? vec4(u * pc.box.z, (p.z - pc.sun.z) * pc.sun.w, 1.0)
                        : vec4(0.0, 0.0, -1.0, 1.0);  // out of the map
}
