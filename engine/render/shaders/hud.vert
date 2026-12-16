#version 460
#extension GL_GOOGLE_include_directive : require
// Collimated HUD lines: each instance is one segment between two directions
// in aircraft body axes, projected at infinity (w = 0) so it stays fixed
// against the world whatever the eye position, and widened to a quad of
// constant pixel width. Drawn on the output image (src/hud_pass.hpp).
#include "common.glsl"

struct Segment {
    vec4 a;  // xyz unit direction (body), w unused
    vec4 b;
};
layout(set = 1, binding = 0, std430) readonly buffer HudSegments {
    Segment segments[];
};

layout(push_constant) uniform Push {
    int view;
    float line_px;  // half width of a line, pixels
    vec2 size;  // output, pixels
} pc;

layout(location = 0) out vec3 out_dir;       // body direction, for the HUD field clip
layout(location = 1) out vec2 out_line;      // x across the line, y along it from the start (px)
layout(location = 2) flat out float out_len; // segment length (px)

void main() {
    const vec2 corners[6] = vec2[](vec2(0, -1), vec2(1, -1), vec2(1, 1), vec2(0, -1), vec2(1, 1),
                                   vec2(0, 1));
    Segment s = segments[gl_InstanceIndex];
    ViewData v = frame.views[pc.view];
    mat3 b2e = mat3(frame.body_to_ecef);
    vec4 ca = v.view_proj * vec4(b2e * s.a.xyz, 0.0);
    vec4 cb = v.view_proj * vec4(b2e * s.b.xyz, 0.0);
    if (ca.w <= 1e-4 || cb.w <= 1e-4) {
        gl_Position = vec4(2.0, 2.0, 2.0, 1.0);  // behind the eye: drop
        out_dir = vec3(0.0);
        out_line = vec2(0.0);
        out_len = 0.0;
        return;
    }
    vec2 vp = pc.size;
    vec2 sa = (ca.xy / ca.w * 0.5 + 0.5) * vp;
    vec2 sb = (cb.xy / cb.w * 0.5 + 0.5) * vp;
    vec2 d = sb - sa;
    float len = length(d);
    vec2 t = len > 1e-3 ? d / len : vec2(1.0, 0.0);
    vec2 n = vec2(-t.y, t.x);
    float hw = pc.line_px + 1.0;
    vec2 c = corners[gl_VertexIndex];
    vec2 pos = mix(sa, sb, c.x) + n * c.y * hw + t * (c.x * 2.0 - 1.0) * hw;
    gl_Position = vec4(pos / vp * 2.0 - 1.0, 0.0, 1.0);
    out_dir = mix(s.a.xyz, s.b.xyz, c.x);
    out_line = vec2(c.y * hw, c.x > 0.5 ? len + hw : -hw);
    out_len = len;
}
