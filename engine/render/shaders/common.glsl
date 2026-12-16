// Shared declarations for every Viper shader: the frame set (set 0, bound
// for every pipeline): the per-frame uniform block and the atmosphere
// tables. A module's own resources are in set 1, declared in its shaders.
// Keep FrameUniforms in sync with src/frame_uniforms.hpp (offsets checked
// there).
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
    vec4 sun_illum;     // rgb solar illuminance at the top of the atmosphere (lux), w unused
    vec4 atmo;          // x bottom radius km, y top radius km, z camera radius km, w AP range km
    vec4 hud_rect;      // HUD field: az min, az max, el min, el max (radians, body)
    vec4 hud_color;     // rgb, already exposed (does not follow the scene), w unused
    vec4 params;        // x unused, y view count, z terrain relief lighting, w mie scale
    vec4 ground_albedo; // rgb albedo of the sphere beyond the theatre, w unused
    mat4 sky_frame;     // rotation ECEF -> sky frame at the reference eye (x towards the
                        // sun's azimuth, z geodetic up): mat3(sky_frame) * d
} frame;

layout(set = 0, binding = 1) uniform sampler2D transmittance_lut;
layout(set = 0, binding = 2) uniform sampler2D multiscatter_lut;
layout(set = 0, binding = 3) uniform sampler2D skyview_lut;
layout(set = 0, binding = 4) uniform sampler3D aerial_lut;
// Written by exposure.comp at the end of each frame (src/exposure.hpp).
layout(set = 0, binding = 5, std430) readonly buffer Exposure {
    float pre_exposure;       // scene target value per cd/m2
    float ev100;
    float average_luminance;  // metered, cd/m2
    float initialised;
} exposure;
// Written by atmo_irradiance.comp before the scene pass.
layout(set = 0, binding = 6, std430) readonly buffer SkyIrradiance {
    vec4 sh[9];  // rgb, ECEF axes, cosine-convolved
} sky_irradiance;

const float PI = 3.14159265358979;
const int AP_SLICES = 32;

// Unit ECEF direction of a pixel (ndc in -1..1, y down) for a view.
vec3 view_ray(ViewData v, vec2 ndc) {
    vec4 f = v.fov;
    vec3 d = vec3(ndc.x * 0.5 * (f.x + f.y) + 0.5 * (f.y - f.x),
                  ndc.y * 0.5 * (f.z + f.w) + 0.5 * (f.w - f.z), 1.0);
    return normalize(mat3(v.cam_to_ecef) * d);
}

// Irradiance from the sky (and the ground below the horizon) on a surface
// at the eye facing n (ECEF unit vector), lux. Excludes the sun's disc.
vec3 sky_irradiance_at(vec3 n) {
    vec4 c[9] = sky_irradiance.sh;
    vec3 e = c[0].rgb * 0.282095 +
             0.488603 * (c[1].rgb * n.y + c[2].rgb * n.z + c[3].rgb * n.x) +
             1.092548 * (c[4].rgb * n.x * n.y + c[5].rgb * n.y * n.z + c[7].rgb * n.x * n.z) +
             c[6].rgb * 0.315392 * (3.0 * n.z * n.z - 1.0) +
             c[8].rgb * 0.546274 * (n.x * n.x - n.y * n.y);
    return max(e, vec3(0.0));
}

// Alpha of the scene target: 0 everywhere except where the combiner glass is
// seen, where it holds the glass's alpha (the HUD's mask).
const float COMBINER_ALPHA = 18.0 / 255.0;

// Largest value written to the half-float scene target.
const float HDR_MAX = 60000.0;

vec3 aces_fitted(vec3 x) {
    // Narkowicz's fit of the ACES filmic curve (2015).
    const float a = 2.51, b = 0.03, c = 2.43, d = 0.59, e = 0.14;
    return clamp((x * (a * x + b)) / (x * (c * x + d) + e), 0.0, 1.0);
}

#endif
