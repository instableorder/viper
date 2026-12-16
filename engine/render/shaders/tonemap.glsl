#ifndef VIPER_TONEMAP_GLSL
#define VIPER_TONEMAP_GLSL
// Filmic curve from the HDR scene (already exposed: src/exposure.hpp) to the
// sRGB swapchain, with a little noise so smooth gradients such as the sky do
// not band into steps of the 8-bit output. tonemap_debug.frag (DEBUG_VIEWS)
// draws a debug view instead: depth, velocity or luminance in false colour.
#include "common.glsl"

layout(set = 1, binding = 0) uniform sampler2DArray hdr_color;  // the scene target
#ifdef DEBUG_VIEWS
layout(set = 1, binding = 1) uniform sampler2DArray scene_depth;     // resolved depth
layout(set = 1, binding = 2) uniform sampler2DArray scene_velocity;  // or the colour if none
#endif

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

#ifdef DEBUG_VIEWS
// False-colour ramp for 0..1: dark blue, cyan, green, yellow, red.
vec3 ramp(float t) {
    t = clamp(t, 0.0, 1.0);
    const vec3 c[5] = vec3[](vec3(0.05, 0.05, 0.35), vec3(0.0, 0.65, 0.9), vec3(0.1, 0.8, 0.2),
                             vec3(0.95, 0.9, 0.1), vec3(0.85, 0.1, 0.05));
    float x = t * 4.0;
    int i = min(int(x), 3);
    return mix(c[i], c[i + 1], x - float(i));
}

// The debug views, as display-referred linear colour.
vec3 debug_view(vec2 uv, vec3 hdr) {
    ivec3 size = textureSize(scene_depth, 0);
    ivec3 p = ivec3(clamp(ivec2(uv * vec2(size.xy)), ivec2(0), size.xy - 1), pc.layer);
    if (pc.view == VIPER_VIEW_DEPTH) {
        // Reverse-Z, infinite far plane: depth = near / distance; 0 is sky.
        float d = texelFetch(scene_depth, p, 0).r;
        if (d <= 0.0) {
            return vec3(0.0);
        }
        float dist = pc.near_plane / d;  // m along the view axis
        return ramp(log2(dist / 0.1) / log2(1.0e6 / 0.1));  // 10 cm .. 1,000 km
    }
    if (pc.view == VIPER_VIEW_VELOCITY) {
        vec2 v = texelFetch(scene_velocity, p, 0).rg;
        if (abs(v.x) >= 16384.0) {
            return vec3(0.1);  // nothing moving drawn: motion from depth and the camera
        }
        float a = atan(v.y, v.x) / (2.0 * PI) + 0.5;
        float m = clamp(log2(1.0 + length(v)) / 6.0, 0.0, 1.0);  // up to 63 px
        return mix(vec3(0.5), ramp(a), m);
    }
    // Luminance: EV100 of the scene's luminance, -2 (blue) .. 18 (red).
    float lum = dot(hdr, vec3(0.2126, 0.7152, 0.0722)) / max(exposure.pre_exposure, 1e-12);
    float ev = log2(max(lum, 1e-6) * 100.0 / 12.5);
    return ramp((ev + 2.0) / 20.0);
}

#endif

void main() {
    // The scene target may differ in size from the output (render scale).
    vec2 uv = in_ndc * 0.5 + 0.5;
    vec3 hdr = texture(hdr_color, vec3(uv, float(pc.layer))).rgb;
#ifdef DEBUG_VIEWS
    out_color = vec4(debug_view(uv, hdr), 1.0);
    return;
#endif
    vec3 ldr = aces_fitted(hdr);
    // The swapchain is sRGB: dither by up to one 8-bit step in its encoding,
    // with a triangular distribution (two uniform values).
    vec2 p = gl_FragCoord.xy;
    float n = ign(p) + ign(p + vec2(37.0, 17.0)) - 1.0;
    vec3 s = clamp(to_srgb(ldr) + n / 255.0, 0.0, 1.0);
    out_color = vec4(from_srgb(s), 1.0);
}

#endif
