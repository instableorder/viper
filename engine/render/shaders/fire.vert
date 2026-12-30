#version 460
#extension GL_GOOGLE_include_directive : require
// The boxes around a fire and its smoke (src/fire_pass.hpp), an instance for each: their sides towards
// the eye. They are nearer than any smoke, so what hides them, as the cockpit does, spares the GPU all
// of the march (fire.frag). From inside a box it is the whole view.
//
// They are drawn a few pixels wider than they are: fire.frag decides for the middle of a block of
// pixels which box is the first on its ray, and that one has to cover all of the block.
#include "fire.glsl"

layout(location = 0) flat out int out_box;

// Corners of the triangles, counter-clockwise from outside: bit 0 x, bit 1 y, bit 2 z.
const int CORNERS[36] = int[](0, 4, 6, 0, 6, 2, 1, 3, 7, 1, 7, 5, 0, 1, 5, 0, 5, 4,
                              2, 6, 7, 2, 7, 3, 0, 2, 3, 0, 3, 1, 4, 5, 7, 4, 7, 6);

void main() {
    ViewData v = frame.views[gl_ViewIndex];
    mat3 axes = fire_axes() * box_axes();
    vec3 eye = (eye_from_reference(v) - pc.origin.xyz) * axes;
    vec3 low = fires[pc.fire].low[gl_InstanceIndex].xyz;
    vec3 high = fires[pc.fire].high[gl_InstanceIndex].xyz;
    float wider = 4.0 * (v.fov.x + v.fov.y) * v.viewport.z;  // for each metre from the eye
    out_box = gl_InstanceIndex;
    // From so near the near plane, or how much wider it is drawn, could cut a hole into it.
    float margin = 1.0 + wider * length(max(abs(low - eye), abs(high - eye)));
    if (all(greaterThan(eye, low - margin)) && all(lessThan(eye, high + margin))) {
        vec2 corner = vec2(gl_VertexIndex == 2 ? 3.0 : -1.0, gl_VertexIndex == 1 ? 3.0 : -1.0);
        gl_Position = gl_VertexIndex < 3 ? vec4(corner, 1.0, 1.0) : vec4(0.0, 0.0, 1.0, 1.0);
        return;
    }
    int c = CORNERS[gl_VertexIndex];
    vec3 side = vec3(c & 1, (c >> 1) & 1, c >> 2);
    vec3 at = mix(low, high, side);
    at += (2.0 * side - 1.0) * wider * length(at - eye);
    gl_Position = v.view_proj * vec4(pc.origin.xyz + axes * at, 1.0);
}
