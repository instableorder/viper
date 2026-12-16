// Included by resolve.frag and resolve_velocity.frag (which also resolves
// the velocity target, by sample 0).
#ifndef VIPER_RESOLVE_GLSL
#define VIPER_RESOLVE_GLSL
// MSAA resolve that keeps bright edges smooth: each sample is weighted by
// 1 / (1 + its brightest channel) before averaging (Karis 2014), so a sample
// of sun-lit sky does not swamp a dark canopy frame's samples and leave a
// stair-stepped edge after the filmic curve. The scene target is already
// exposed, so 1 is about display white.
#include "common.glsl"

layout(set = 1, binding = 0) uniform sampler2DMSArray scene_ms;
#ifdef VELOCITY
layout(set = 1, binding = 1) uniform sampler2DMSArray velocity_ms;
layout(location = 1) out vec2 out_velocity;
#endif

layout(location = 0) in vec2 in_ndc;
layout(location = 0) out vec4 out_color;
layout(push_constant) uniform PushBlock {
    ResolvePush pc;
};

void main() {
    ivec3 p = ivec3(ivec2(gl_FragCoord.xy), gl_ViewIndex);
    vec3 sum = vec3(0.0);
    float weight = 0.0;
    float alpha = 0.0;  // the HUD's combiner mask: a plain average
    for (int s = 0; s < pc.samples; ++s) {
        vec4 c = texelFetch(scene_ms, p, s);
        float w = 1.0 / (1.0 + max(c.r, max(c.g, c.b)));
        sum += c.rgb * w;
        weight += w;
        alpha += c.a;
    }
    out_color = vec4(sum / weight, alpha / float(pc.samples));
#ifdef VELOCITY
    // Sample 0: an average of motions (or of motion and "none") means nothing.
    out_velocity = texelFetch(velocity_ms, p, 0).rg;
#endif
}

#endif
