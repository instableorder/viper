#version 460
#extension GL_GOOGLE_include_directive : require
// The stress scene's surfaces: flat colour, Lambert, lit by the sun and the
// sky and seen through the haze in physical units like the rest of the scene
// (model.glsl is the pattern). No textures, no cast shadows: the measurement
// is the draw path.
#include "atmosphere.glsl"
#ifdef SUN_SHADOWS
#include "sun_visibility.glsl"

layout(push_constant) uniform Push {
    StressPush pc;
};
#endif

layout(set = 1, binding = 6, std430) readonly buffer Materials {
    vec4 albedo[];  // rgb linear
};

layout(location = 0) in vec3 in_rel;
layout(location = 1) in vec3 in_normal;
layout(location = 2) flat in int in_material;
layout(location = 0) out vec4 out_color;

void main() {
#ifdef SUN_SHADOWS
    vec3 drx = dFdx(in_rel);
    vec3 dry = dFdy(in_rel);
#endif
    vec3 base = albedo[in_material].rgb;
    vec3 n = normalize(in_normal);
    if (!gl_FrontFacing) {
        n = -n;
    }
    ViewData v = frame.views[0];
    vec3 sun = frame.sun_dir.xyz;
    float r_eye = bottom_radius() + v.eye_up.w * 1e-3;
    vec3 p = v.eye_up.xyz * r_eye + in_rel * 1e-3;
    float r = length(p);
    vec3 sun_t = sun_transmittance(r, dot(p / r, sun));
    vec3 sun_e = frame.sun_illum.rgb * sun_t;
#ifdef SUN_SHADOWS
    // Trees (the instanced draws) receive nothing: per pixel on their few
    // facets it would only be noise.
    if (pc.instanced == 0) {
        sun_e *= sun_visibility(in_rel, drx, dry, n);
    }
#endif
    vec3 lit = base / PI * (max(dot(n, sun), 0.0) * sun_e + sky_irradiance_at(n));

    vec4 ap = aerial_perspective(in_rel);
    vec3 L = lit * ap.a + ap.rgb * frame.sun_illum.rgb;
    out_color = vec4(min(L * exposure.pre_exposure, vec3(HDR_MAX)), 0.0);
}
