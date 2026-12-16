#version 460
#extension GL_GOOGLE_include_directive : require
// Terrain shading: imagery albedo lit by the sun through the atmosphere and
// by the sky, then haze from the volume all views share.
#include "atmosphere.glsl"

layout(set = 1, binding = 0) uniform sampler2DArray terrain_albedo;

layout(location = 0) in vec3 in_rel;
layout(location = 1) in vec3 in_normal;
layout(location = 2) in vec2 in_uv;
layout(location = 3) flat in float in_layer;
layout(location = 0) out vec4 out_color;

void main() {
    int view = gl_ViewIndex;
    ViewData v = frame.views[view];
    vec3 albedo = texture(terrain_albedo, vec3(in_uv, in_layer)).rgb;
    vec3 n = normalize(in_normal);
    vec3 sun = frame.sun_dir.xyz;
    vec3 up = v.eye_up.xyz;
    float r_eye = bottom_radius() + v.eye_up.w * 1e-3;
    vec3 p = up * r_eye + in_rel * 1e-3;
    float r = length(p);
    vec3 pu = p / r;
    vec3 sun_t = sun_transmittance(r, dot(pu, sun));
    // Imagery already carries the shading of its own sun, so only part of
    // the relief lighting is applied (frame.params.z).
    float ndl = mix(max(dot(pu, sun), 0.0), max(dot(n, sun), 0.0), frame.params.z);
    // Illuminance (lux) from the sun through the atmosphere and from the sky.
    vec3 e = frame.sun_illum.rgb * sun_t * ndl + sky_irradiance_at(n);
    vec3 lit = albedo / PI * e;  // Lambertian: luminance, cd/m2
    vec4 ap = aerial_perspective(in_rel);
    vec3 L = lit * ap.a + ap.rgb * frame.sun_illum.rgb;
    out_color = vec4(min(L * exposure.pre_exposure, vec3(HDR_MAX)), 0.0);
}
