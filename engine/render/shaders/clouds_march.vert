#version 460
#extension GL_GOOGLE_include_directive : require
// One triangle over the march image, with the light that is the same for every ray: worked out for
// each of millions of rays it cost a tenth of the march.
#include "common.glsl"

layout(location = 0) out vec2 out_ndc;
layout(location = 1) flat out vec3 out_from_sky;
layout(location = 2) flat out vec3 out_from_ground;

void main() {
    vec2 uv = vec2((gl_VertexIndex << 1) & 2, gl_VertexIndex & 2);
    out_ndc = uv * 2.0 - 1.0;
    gl_Position = vec4(out_ndc, 0.0, 1.0);
    vec3 up = frame.views[gl_ViewIndex].eye_up.xyz;
    // From a whole half of the view, where the irradiance weighs it by the angle.
    out_from_sky = 2.0 * sky_irradiance_at(up);
    // The ground lies in the shade of the layered clouds.
    vec2 on_ground = frame.cloud_light_under[VIPER_CLOUDS_SHEETS + 1].xy;
    out_from_ground = 1.5 * (on_ground.x + on_ground.y) * sky_irradiance_at(-up);
}
