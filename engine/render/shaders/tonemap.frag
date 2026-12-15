#version 460
#extension GL_GOOGLE_include_directive : require
// Exposure and filmic curve from the HDR scene to the (sRGB) swapchain.
#include "common.glsl"

layout(set = 1, binding = 0) uniform sampler2DArray hdr_color;  // the scene target

layout(location = 0) in vec2 in_ndc;
layout(location = 0) out vec4 out_color;
layout(push_constant) uniform Push {
    int layer;
} pc;

void main() {
    // The scene target may differ in size from the output (render scale).
    vec3 hdr = texture(hdr_color, vec3(in_ndc * 0.5 + 0.5, float(pc.layer))).rgb;
    out_color = vec4(aces_fitted(hdr * frame.sun_illum.w), 1.0);
}
