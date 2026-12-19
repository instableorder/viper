#version 460
#extension GL_GOOGLE_include_directive : require
// Cockpit display line coverage, added onto the display image (black).
#include "shared.h"

layout(push_constant) uniform PushBlock {
    DisplayPush pc;
};

layout(location = 0) in vec2 in_line;
layout(location = 1) flat in float in_len;
layout(location = 2) flat in vec3 in_colour;
layout(location = 0) out vec4 out_color;

void main() {
    float hw = pc.line_px;
    float across = abs(in_line.x);
    float beyond = max(max(-in_line.y, in_line.y - in_len), 0.0);  // past an end (px)
    float cover = clamp(hw + 0.5 - across, 0.0, 1.0) * clamp(hw + 0.5 - beyond, 0.0, 1.0);
    if (cover <= 0.0) {
        discard;
    }
    out_color = vec4(in_colour, cover);
}
