#version 460
#extension GL_GOOGLE_include_directive : require
// Cockpit display lines (src/display_pass.hpp): each instance is one segment
// in the display image's pixels, widened to a quad of constant width with
// room for its antialiased edge and round-ish ends, like the HUD's.
#include "shared.h"

layout(set = 1, binding = 0, std430) readonly buffer DisplaySegments {
    DisplaySegment segments[];
};

layout(push_constant) uniform PushBlock {
    DisplayPush pc;
};

layout(location = 0) out vec2 out_line;       // x across the line, y along it from the start (px)
layout(location = 1) flat out float out_len;  // segment length (px)
layout(location = 2) flat out vec3 out_colour;

void main() {
    const vec2 corners[6] = vec2[](vec2(0, -1), vec2(1, -1), vec2(1, 1), vec2(0, -1), vec2(1, 1),
                                   vec2(0, 1));
    DisplaySegment s = segments[gl_InstanceIndex];
    vec2 a = s.ab.xy;
    vec2 b = s.ab.zw;
    vec2 d = b - a;
    float len = length(d);
    vec2 t = len > 1e-3 ? d / len : vec2(1.0, 0.0);
    vec2 n = vec2(-t.y, t.x);
    float hw = pc.line_px + 1.0;
    vec2 c = corners[gl_VertexIndex];
    vec2 pos = mix(a, b, c.x) + n * c.y * hw + t * (c.x * 2.0 - 1.0) * hw;
    gl_Position = vec4(pos / pc.size * 2.0 - 1.0, 0.0, 1.0);
    out_line = vec2(c.y * hw, c.x > 0.5 ? len + hw : -hw);
    out_len = len;
    out_colour = s.colour.rgb;
}
