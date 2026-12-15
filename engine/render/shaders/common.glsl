// Shared declarations for every Viper shader: the per-frame uniform block
// and the descriptor bindings (one set for all pipelines; a pipeline only
// touches the bindings it uses). Keep in sync with FrameUniforms in
// src/frame_uniforms.hpp.
#ifndef VIPER_COMMON_GLSL
#define VIPER_COMMON_GLSL

#extension GL_EXT_multiview : enable

struct ViewData {
    mat4 view_proj;    // camera-relative ECEF metres -> clip (reverse-Z, infinite far)
    mat4 cam_to_ecef;  // rotation: camera axes (x right, y down, z forward) -> ECEF
    vec4 fov;          // tangents: left, right, up, down
    vec4 eye_up;       // xyz geodetic up at the eye (ECEF), w eye height above ellipsoid (m)
    vec4 viewport;     // width, height, 1/width, 1/height (pixels)
};

layout(set = 0, binding = 0, std140) uniform FrameUniforms {
    ViewData views[2];
    mat4 cockpit;       // cockpit model (body axes, metres from the design eye) -> camera-relative ECEF
    mat4 body_to_ecef;  // rotation, aircraft body axes (x fwd, y right, z down) -> ECEF
    vec4 sun_dir;       // ECEF unit vector to the sun, w = cos of the sun's angular radius
    vec4 sun_illum;     // rgb solar illuminance at the top of the atmosphere, w = exposure
    vec4 atmo;          // x bottom radius km, y top radius km, z camera radius km, w AP range km
    vec4 hud_rect;      // HUD field: az min, az max, el min, el max (radians, body)
    vec4 hud_color;     // rgb radiance (pre-exposure), w line half width in pixels
    vec4 params;        // x time s, y view count, z terrain relief lighting, w mie scale
    vec4 ground_albedo; // rgb albedo of the sphere beyond the theatre, w unused
} frame;

layout(set = 0, binding = 1) uniform sampler2D transmittance_lut;
layout(set = 0, binding = 2) uniform sampler2D multiscatter_lut;
layout(set = 0, binding = 3) uniform sampler2D skyview_lut;
layout(set = 0, binding = 4) uniform sampler3D aerial_lut;
layout(set = 0, binding = 5) uniform sampler2DArray terrain_albedo;
layout(set = 0, binding = 7) uniform sampler2DArray hdr_color;

const float PI = 3.14159265358979;
const int AP_SLICES = 32;
const int AP_SIZE = 32;

// Unit ECEF direction of a pixel (ndc in -1..1, y down) for a view.
vec3 view_ray(ViewData v, vec2 ndc) {
    vec4 f = v.fov;
    vec3 d = vec3(ndc.x * 0.5 * (f.x + f.y) + 0.5 * (f.y - f.x),
                  ndc.y * 0.5 * (f.z + f.w) + 0.5 * (f.w - f.z), 1.0);
    return normalize(mat3(v.cam_to_ecef) * d);
}

vec3 aces_fitted(vec3 x) {
    // Narkowicz's fit of the ACES filmic curve (2015).
    const float a = 2.51, b = 0.03, c = 2.43, d = 0.59, e = 0.14;
    return clamp((x * (a * x + b)) / (x * (c * x + d) + e), 0.0, 1.0);
}

#endif
