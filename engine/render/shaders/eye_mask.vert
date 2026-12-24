#version 460
#extension GL_GOOGLE_include_directive : require
// The hidden-area mask (src/eye_mask_pass.hpp): depth 1 (the near plane) where
// the headset's lenses show nothing, so nothing drawn after it is shaded there.
#include "common.glsl"
#include "eye_mask.h"

layout(location = 0) in vec3 in_vertex;  // xy tangents (eye_mask.h), z the eye

void main() {
    vec2 ndc = eye_mask_ndc(frame.views[gl_ViewIndex].fov, in_vertex.xy);
    // Both eyes' triangles are in one draw: the other eye's are clipped away.
    gl_Position = int(in_vertex.z) == gl_ViewIndex ? vec4(ndc, 1.0, 1.0) : vec4(0.0, 0.0, -1.0, 1.0);
}
