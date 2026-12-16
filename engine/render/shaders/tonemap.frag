#version 460
#extension GL_GOOGLE_include_directive : require
// Filmic curve from the HDR scene (already exposed: src/exposure.hpp) to the
// sRGB swapchain, with a little noise so smooth gradients such as the sky do
// not band into steps of the 8-bit output.
#include "common.glsl"

layout(set = 1, binding = 0) uniform sampler2DArray hdr_color;  // the scene target

layout(location = 0) in vec2 in_ndc;
layout(location = 0) out vec4 out_color;
layout(push_constant) uniform PushBlock {
    TonemapPush pc;
};

vec3 to_srgb(vec3 c) {
    return mix(c * 12.92, 1.055 * pow(c, vec3(1.0 / 2.4)) - 0.055, step(0.0031308, c));
}

vec3 from_srgb(vec3 c) {
    return mix(c / 12.92, pow((c + 0.055) / 1.055, vec3(2.4)), step(0.04045, c));
}

// Interleaved gradient noise (Jimenez 2014), 0..1, fixed per pixel.
float ign(vec2 p) {
    return fract(52.9829189 * fract(dot(p, vec2(0.06711056, 0.00583715))));
}

void main() {
    // The scene target may differ in size from the output (render scale).
    vec3 hdr = texture(hdr_color, vec3(in_ndc * 0.5 + 0.5, float(pc.layer))).rgb;
    vec3 ldr = aces_fitted(hdr);
    // The swapchain is sRGB: dither by up to one 8-bit step in its encoding,
    // with a triangular distribution (two uniform values).
    vec2 p = gl_FragCoord.xy;
    float n = ign(p) + ign(p + vec2(37.0, 17.0)) - 1.0;
    vec3 s = clamp(to_srgb(ldr) + n / 255.0, 0.0, 1.0);
    out_color = vec4(from_srgb(s), 1.0);
}
