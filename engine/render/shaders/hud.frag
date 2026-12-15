#version 460
#extension GL_GOOGLE_include_directive : require
#include "common.glsl"

layout(location = 0) in vec3 in_dir;
layout(location = 1) in vec2 in_line;
layout(location = 2) flat in float in_len;
layout(location = 0) out vec4 out_color;

void main() {
    // Only inside the combiner's field of view.
    float az = atan(in_dir.y, in_dir.x);
    float el = atan(-in_dir.z, length(in_dir.xy));
    vec4 f = frame.hud_rect;
    if (az < f.x || az > f.y || el < f.z || el > f.w) {
        discard;
    }
    float hw = frame.hud_color.w;
    float across = abs(in_line.x);
    float beyond = max(max(-in_line.y, in_line.y - in_len), 0.0);  // past an end (px)
    float cover = clamp(hw + 0.5 - across, 0.0, 1.0) * clamp(hw + 0.5 - beyond, 0.0, 1.0);
    if (cover <= 0.0) {
        discard;
    }
    out_color = vec4(frame.hud_color.rgb, cover);
}
