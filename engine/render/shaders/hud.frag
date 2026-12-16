#version 460
#extension GL_GOOGLE_include_directive : require
// HUD line coverage, on the output image after tonemapping: only inside the
// combiner's field and where the scene pass saw the combiner glass.
#include "common.glsl"

layout(set = 1, binding = 1) uniform sampler2DArray scene;  // alpha: combiner mask

layout(push_constant) uniform Push {
    int view;
    float line_px;  // half width of a line, pixels
    vec2 size;  // output, pixels
} pc;

layout(location = 0) in vec3 in_dir;
layout(location = 1) in vec2 in_line;
layout(location = 2) flat in float in_len;
layout(location = 0) out vec4 out_color;

void main() {
    float az = atan(in_dir.y, in_dir.x);
    float el = atan(-in_dir.z, length(in_dir.xy));
    vec4 f = frame.hud_rect;
    if (az < f.x || az > f.y || el < f.z || el > f.w) {
        discard;
    }
    float hw = pc.line_px;
    float across = abs(in_line.x);
    float beyond = max(max(-in_line.y, in_line.y - in_len), 0.0);  // past an end (px)
    float cover = clamp(hw + 0.5 - across, 0.0, 1.0) * clamp(hw + 0.5 - beyond, 0.0, 1.0);
    // The scene target may be a different size (render scale): sample by uv.
    float mask = texture(scene, vec3(gl_FragCoord.xy / pc.size, float(pc.view))).a;
    cover *= clamp(mask / COMBINER_ALPHA, 0.0, 1.0);
    if (cover <= 0.0) {
        discard;
    }
    // The HUD's light, through the same filmic curve as the scene so the
    // look matches; added on top of the tonemapped picture.
    out_color = vec4(aces_fitted(frame.hud_color.rgb), cover);
}
