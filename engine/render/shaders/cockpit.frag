#version 460
#extension GL_GOOGLE_include_directive : require
// Placeholder cockpit: matte colours lit by the sun and the sky; no
// shadows yet. Alpha below 1 is glass (combiner, canopy).
#include "atmosphere.glsl"

layout(location = 0) in vec3 in_normal;
layout(location = 1) in vec4 in_color;
layout(location = 2) in vec3 in_from_eye;
layout(location = 0) out vec4 out_color;

void main() {
    // Placeholder geometry has no consistent winding: light the side that
    // faces the eye.
    vec3 n = normalize(in_normal);
    if (dot(n, in_from_eye) > 0.0) {
        n = -n;
    }
    vec3 sun = frame.sun_dir.xyz;
    vec3 up = frame.views[0].eye_up.xyz;
    float r = frame.atmo.z;
    vec3 sun_t = sun_transmittance(r, dot(up, sun));
    vec3 sky = texture(skyview_lut, skyview_uv(vec3(0.0, 0.0, 1.0), r)).rgb * PI;
    vec3 albedo = in_color.rgb;
    vec3 lit = albedo / PI * (sun_t * max(dot(n, sun), 0.0) + sky * (0.35 + 0.25 * dot(n, up)));
    out_color = vec4(lit * frame.sun_illum.rgb, in_color.a);
}
