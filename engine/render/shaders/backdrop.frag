#version 460
#extension GL_GOOGLE_include_directive : require
// The backdrop beyond the theatre: ground of one material, lit by the sun
// through the atmosphere and by the sky, then hazed like the terrain.
#include "atmosphere.glsl"
#include "materials.glsl"

layout(location = 0) in vec3 in_rel;
layout(location = 1) in vec3 in_normal;
layout(location = 2) in vec2 in_uv;
layout(location = 3) flat in float in_layer;  // the material (draw_backdrop)
layout(location = 0) out vec4 out_color;

void main() {
    ViewData v = frame.views[gl_ViewIndex];
    vec3 n = normalize(in_normal);  // the ellipsoid's up
    vec3 sun = frame.sun_dir.xyz;
    float r_eye = bottom_radius() + v.eye_up.w * 1e-3;
    vec3 p = v.eye_up.xyz * r_eye + in_rel * 1e-3;
    float r = length(p);
    vec3 sun_t = sun_transmittance(r, dot(p / r, sun));
    vec3 e = frame.sun_illum.rgb * sun_t * max(dot(n, sun), 0.0) + sky_irradiance_at(n);
    vec3 lit = material_albedo(uint(in_layer), in_uv) / PI * e;
    vec4 ap = aerial_perspective(in_rel);
    vec3 L = lit * ap.a + ap.rgb * frame.sun_illum.rgb;
    out_color = vec4(min(L * exposure.pre_exposure, vec3(HDR_MAX)), 0.0);
}
