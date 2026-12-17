#version 460
// Product UI (RmlUi) geometry: 2D vertices in pixels, premultiplied colour,
// texture coordinates. The push constants carry the element's transform
// with the pixel-to-clip projection already applied (src/rml_pass.cpp).

layout(push_constant) uniform PushBlock {
    mat4 transform;    // clip from pixels: projection * element transform
    vec2 translation;  // pixels, added before the transform
    uint srgb_output;  // 1: the output is an sRGB format (convert in the fragment shader)
    uint pad;
} pc;

layout(location = 0) in vec2 in_pos;
layout(location = 1) in vec4 in_color;  // premultiplied, sRGB-encoded
layout(location = 2) in vec2 in_uv;

layout(location = 0) out vec4 out_color;
layout(location = 1) out vec2 out_uv;

void main() {
    out_color = in_color;
    out_uv = in_uv;
    gl_Position = pc.transform * vec4(in_pos + pc.translation, 0.0, 1.0);
}
