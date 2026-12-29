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
    mat3 to_local = mat3(frame.sky_frame);
    vec3 ld = to_local * dir;
    vec3 L = texture(skyview_lut, skyview_uv(ld, r, float(textureSize(skyview_lut, 0).x))).rgb;
    float c = dot(dir, sun);
    float cos_radius = frame.sun_dir.w;
    if (c > cos_radius - 2e-5 && ray_sphere(vec3(0.0, 0.0, r), ld, bottom_radius()) < 0.0) {
        float solid_angle = 2.0 * PI * (1.0 - cos_radius);
        float edge = smoothstep(cos_radius - 2e-5, cos_radius + 2e-5, c);
        L += transmittance_to_top(r, ld.z) * (edge / solid_angle);
    }
    if (c > 0.9) {
        // So bright a disc has no sharp edge for the eye, it shines a little beyond. No more than that: a headset's lenses add their own.
        float off = degrees(acos(min(c, 1.0)));
        float glare = 2.2 * exp(-off * off * 2.2) + 0.22 * exp(-1.4 * off) + 0.008 * exp(-0.35 * off);
        L += transmittance_to_top(r, max(ld.z, 0.0)) * glare * smoothstep(-0.02, 0.02, ld.z + 0.01);
    }
    out_color = vec4(min(L * frame.sun_illum.rgb * exposure.pre_exposure, vec3(HDR_MAX)), 0.0);
}
