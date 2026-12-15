#version 460
#extension GL_GOOGLE_include_directive : require
// Exposure and filmic curve from the HDR scene to the (sRGB) swapchain.
#include "common.glsl"

layout(location = 0) in vec2 in_ndc;
layout(location = 0) out vec4 out_color;
layout(push_constant) uniform Push {
    int layer;
} pc;

void main() {
    vec3 hdr = texelFetch(hdr_color, ivec3(ivec2(gl_FragCoord.xy), pc.layer), 0).rgb;
    out_color = vec4(aces_fitted(hdr * frame.sun_illum.w), 1.0);
}
