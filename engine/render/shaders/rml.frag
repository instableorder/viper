#version 460
// Product UI (RmlUi) fragments: vertex colour times texture (both
// premultiplied, sRGB-encoded, as RmlUi and CSS define them). On an sRGB
// output the colour is decoded here, since the hardware encodes on write;
// blending then happens in linear light, which makes translucent edges a
// little lighter than in a browser (acceptable for menus).

layout(set = 0, binding = 0) uniform sampler2D tex;

layout(push_constant) uniform PushBlock {
    mat4 transform;
    vec2 translation;
    uint srgb_output;
    uint pad;
} pc;

layout(location = 0) in vec4 in_color;
layout(location = 1) in vec2 in_uv;

layout(location = 0) out vec4 out_color;

vec3 srgb_to_linear(vec3 c) {
    return mix(c / 12.92, pow((c + 0.055) / 1.055, vec3(2.4)), greaterThan(c, vec3(0.04045)));
}

void main() {
    vec4 c = in_color * texture(tex, in_uv);
    if (pc.srgb_output != 0u && c.a > 0.0) {
        c.rgb = srgb_to_linear(clamp(c.rgb / c.a, 0.0, 1.0)) * c.a;
    }
    out_color = c;
}
