#version 460
#extension GL_GOOGLE_include_directive : require
// Sky where nothing else was drawn: the sky-view table plus the sun's disc.
#include "atmosphere.glsl"

layout(location = 0) in vec2 in_ndc;
layout(location = 0) out vec4 out_color;

void main() {
    ViewData v = frame.views[gl_ViewIndex];
    vec3 dir = view_ray(v, in_ndc);
    vec3 sun = frame.sun_dir.xyz;
    float r = frame.atmo.z;
    mat3 to_local = sky_frame(frame.views[0].eye_up.xyz, sun);
    vec3 ld = to_local * dir;
    vec3 L = texture(skyview_lut, skyview_uv(ld, r)).rgb;
    float c = dot(dir, sun);
    float cos_radius = frame.sun_dir.w;
    if (c > cos_radius - 2e-5 && ray_sphere(vec3(0.0, 0.0, r), ld, bottom_radius()) < 0.0) {
        float solid_angle = 2.0 * PI * (1.0 - cos_radius);
        float edge = smoothstep(cos_radius - 2e-5, cos_radius + 2e-5, c);
        L += transmittance_to_top(r, ld.z) * (edge / solid_angle);
    }
    out_color = vec4(min(L * frame.sun_illum.rgb * exposure.pre_exposure, vec3(HDR_MAX)), 0.0);
}
