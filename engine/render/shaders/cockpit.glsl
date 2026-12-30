// Placeholder cockpit: matte colours lit by the sun and the sky, in physical
// units like the rest of the scene; no shadows yet. Alpha below 1 is glass
// (combiner, canopy). Screens add their display image (CockpitPush) as
// emitted light. Included by cockpit.frag and cockpit_velocity.frag
// (which also writes the velocity target).
#ifndef VIPER_COCKPIT_GLSL
#define VIPER_COCKPIT_GLSL
#include "atmosphere.glsl"
#include "cloud_shade.glsl"
#include "triangles.glsl"
#include "materials.glsl"

layout(push_constant) uniform PushBlock {
    CockpitPush pc;
};

layout(location = 0) in vec3 in_normal;
layout(location = 1) in vec4 in_color;
layout(location = 2) in vec3 in_from_eye;
layout(location = 3) in vec2 in_uv;
layout(location = 0) out vec4 out_color;
#ifdef VELOCITY
// Fixed to the head: no motion on the screen.
layout(location = 1) out vec2 out_velocity;
#endif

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
    vec3 albedo = in_color.rgb;
    // Sun plus sky irradiance; the cockpit shades itself, which the placeholder
    // approximates by letting in 60% of the open sky's light (no shadows yet).
    CloudShade cloud = cloud_shade(vec3(0.0));
    vec3 spread = sun_t * (max(dot(up, sun), 0.0) * cloud.spread * (0.5 + 0.5 * dot(n, up)));
    vec3 e = frame.sun_illum.rgb * (sun_t * (max(dot(n, sun), 0.0) * cloud.sun) + 0.6 * spread) +
             0.6 * cloud.sky * sky_irradiance_at(n);
    vec3 lit = albedo / PI * e;
    if (pc.display >= 0) {
        lit += pc.display_luminance *
               material_texture(pc.display, VIPER_SAMPLER_LINEAR_CLAMP, in_uv).rgb;
    }
    // Alpha: glass blends with its own alpha, and the scene target's alpha
    // then marks where the combiner glass is seen (the HUD's mask, see
    // src/hud_pass.hpp); opaque parts clear it.
    out_color = vec4(min(lit * exposure.pre_exposure, vec3(HDR_MAX)),
                     in_color.a < 1.0 ? in_color.a : 0.0);
#ifdef VELOCITY
    out_velocity = vec2(0.0);
#endif
    out_color = with_triangles(out_color);
}

#endif
