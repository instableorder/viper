// The cloud march (src/clouds_pass.hpp), at the march resolution: one ray per
// pixel through the layer shell, from the eye to the scene's surface or the
// layer's far side, in the multiview path (one pass for every eye).
//
// Writes the march image, the whole interface to the next stage:
//   location 0   rgb the clouds' in-scattered radiance along the ray, haze
//                applied, scaled by the pre-exposure; a the transmittance
//   location 1   the distance along the ray to the surface the march stopped at
// A temporal stage would sit between this and the upsample and read both.
#include "clouds.glsl"

layout(set = 1, binding = 0) uniform sampler2DArray scene_depth;  // resolved, full size

layout(location = 0) in vec2 in_ndc;
layout(location = 0) out vec4 out_march;
layout(location = 1) out float out_distance;

void main() {
    ViewData v = frame.views[gl_ViewIndex];
    eye_noise = noise_origin(v);
    vec3 dir = view_ray(v, in_ndc);
    float scale = ray_scale(v, in_ndc);

    // Nearest depth under the pixel: the march stops at the closest surface in
    // its footprint, and the upsample takes the pixel only where that fits.
    ivec2 full = textureSize(scene_depth, 0).xy;
    ivec2 centre_px = ivec2((in_ndc * 0.5 + 0.5) * vec2(full));
    int span = clamp(int(ceil(float(full.x) / pc.march_width)), 1, 4);  // full-size pixels per march pixel
    // Depth 1 is the hidden-area mask (eye_mask.vert), no surface: it must not
    // cut the march short for the visible pixels beside it.
    float depth = 0.0;
    bool visible = false;
    for (int y = 0; y < span; ++y) {
        for (int x = 0; x < span; ++x) {
            ivec2 p = clamp(centre_px + ivec2(x, y) - span / 2, ivec2(0), full - 1);
            float d = texelFetch(scene_depth, ivec3(p, gl_ViewIndex), 0).r;
            if (d < 1.0) {
                depth = max(depth, d);
                visible = true;
            }
        }
    }
    if (!visible) {
        depth = 1.0;
    }
    float surface = surface_distance(depth, scale);
    out_march = vec4(0.0, 0.0, 0.0, 1.0);
    out_distance = surface;
    if (!visible) {
        return;  // nobody sees it
    }

    float base = pc.layer.x;
    float top = base + pc.layer.y;
    vec2 piece = shell_first_piece(bottom_radius() * 1000.0, v.eye_up.w, dot(dir, v.eye_up.xyz), base, top);
    float t0 = piece.x;
    float length_m = min(min(piece.y, surface), MAX_RANGE_M) - t0;
    if (length_m <= 0.0) {
        return;
    }

    vec3 sun = frame.sun_dir.xyz;
#ifdef CLOUDS_TARGET
    vec4 phase = sun_phase(dot(dir, sun));
#else
    float phase = sun_phase(dot(dir, sun));
#endif
    float pixel_angle = (v.fov.x + v.fov.y) / pc.march_width;
    vec3 centre = v.eye_up.xyz * (bottom_radius() * 1000.0 + v.eye_up.w);
    float n = float(pc.steps);
    // gl_FragCoord is the same in both eyes, so they share the fixed offset.
    float pixel_offset = pc.step_offset == VIPER_CLOUDS_OFFSET_FIXED
                             ? hash_unit(uvec3(gl_FragCoord.xy, 0u)) : 0.5;

    vec3 radiance = vec3(0.0);
    float transmittance = 1.0;
    float weighted_distance = 0.0;
    float weight_sum = 0.0;
    for (int i = 0; i < pc.steps; ++i) {
        // Steps lengthen with distance: u^2 packs them near the eye and the horizon still gets some.
        float u_mid = (float(i) + 0.5) / n;
        float t_mid = t0 + length_m * u_mid * u_mid;
        float offset = pc.step_offset == VIPER_CLOUDS_OFFSET_WORLD
                           ? world_dither(v, dir * t_mid, t_mid, pixel_angle) : pixel_offset;
        float u = (float(i) + offset) / n;
        float t = t0 + length_m * u * u;
        float dt = length_m * (2.0 * float(i) + 1.0) / (n * n);
        vec3 rel = dir * t;
        float h = height_at(v, rel);
        float density = cloud_density(rel, h);
        if (density <= 0.002) {
            continue;
        }
        float sigma = SIGMA_E * pc.layer.w * density;

        vec3 p = centre + rel;
        float r = length(p);
        vec3 up = p / r;
        vec3 sun_e = frame.sun_illum.rgb * sun_transmittance(bottom_radius() + h * 1e-3, dot(up, sun));
        float tau = sun_optical_depth(v, rel, sun);
        float hf = (h - base) / pc.layer.y;
        // The sky above and the ground below, brighter at the top; as radiance, not irradiance.
        vec3 ambient = mix(sky_irradiance_at(-up), sky_irradiance_at(up), 0.5 + 0.5 * hf) / PI;
        vec3 scattered = sun_e * sun_scatter(phase, tau) + ambient * mix(0.6, 1.0, hf);

        float step_t = exp(-sigma * dt);
        float w = transmittance * (1.0 - step_t);
        radiance += w * scattered;
        weighted_distance += w * t;
        weight_sum += w;
        transmittance *= step_t;
        if (transmittance < 0.01) {
            transmittance = 0.0;
            break;
        }
    }
    if (weight_sum <= 0.0) {
        return;
    }

    // Haze up to the cloud's mean distance: the cloud is seen through it, and
    // what the cloud hides is seen without it (the scene's own haze, in front of the cloud, stays).
    float cloud_distance = weighted_distance / weight_sum;
    vec4 ap = aerial_perspective(dir * cloud_distance);
    vec3 haze = ap.rgb * frame.sun_illum.rgb;
    float opacity = 1.0 - transmittance;
    radiance = radiance * ap.a + haze * opacity;
    // Fade out towards the range limit, so the layer's edge never pops.
    float fade = 1.0 - smoothstep(0.6, 1.0, cloud_distance / MAX_RANGE_M);
    radiance *= fade;
    transmittance = mix(1.0, transmittance, fade);
    out_march = vec4(min(radiance * exposure.pre_exposure, vec3(HDR_MAX)), transmittance);
}
