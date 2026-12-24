// The cloud march (src/clouds_pass.hpp), at the march resolution: one ray per
// pixel through the layer shell, from the eye to the scene's surface or the
// layer's far side, in the multiview path (one pass for every eye). The steps
// are march_clouds (clouds_ray.h); here is what they meet.
//
// Writes the march image, the whole interface to the next stage:
//   location 0   rgb the clouds' in-scattered radiance along the ray, haze
//                applied, scaled by the pre-exposure; a the transmittance
//   location 1   the distance along the ray to the surface the march stopped at
// A temporal stage would sit between this and the upsample and read both.
#include "clouds.glsl"
#include "clouds_ray.h"

layout(set = 1, binding = 0) uniform sampler2DArray scene_depth;  // resolved, full size

layout(location = 0) in vec2 in_ndc;
layout(location = 0) out vec4 out_march;
layout(location = 1) out float out_distance;

// The ray being marched, set before march_clouds.
vec3 ray_dir;
vec3 ray_centre;  // the eye from the planet's centre, m
float ray_phase;

float ray_density(float t) {
    vec3 rel = ray_dir * t;
    return cloud_density(rel, height_at(frame.views[gl_ViewIndex], rel));
}

float ray_sun_density(float t, float s) {
    vec3 rel = ray_dir * t + frame.sun_dir.xyz * s;
    float h = height_at(frame.views[gl_ViewIndex], rel);
    if (h >= pc.layer.x + pc.layer.y) {
        return 0.0;  // above the layer
    }
    return cloud_density_smooth(rel, h);
}

vec3 ray_light(float t, float density) {
    vec3 rel = ray_dir * t;
    float h = height_at(frame.views[gl_ViewIndex], rel);
    vec3 up = normalize(ray_centre + rel);
    vec3 sun_e = frame.sun_illum.rgb * sun_transmittance(bottom_radius() + h * 1e-3, dot(up, frame.sun_dir.xyz));
    float hf = (h - pc.layer.x) / pc.layer.y;
    return sun_e * cloud_sunlight(ray_phase, density, sun_optical_depth(t)) +
           cloud_ambient(sky_irradiance_at(-up), sky_irradiance_at(up), hf);
}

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

    ray_dir = dir;
    ray_centre = v.eye_up.xyz * (bottom_radius() * 1000.0 + v.eye_up.w);
    ray_phase = cloud_phase(dot(dir, frame.sun_dir.xyz));
    float offset = 0.5;
    if (pc.step_offset == VIPER_CLOUDS_OFFSET_WORLD) {
        // Where the ray enters the layer. Rays from inside it all enter at the eye, and the picture
        // would pulse with the one cell they share.
        float at = max(t0, 500.0);
        offset = world_dither(v, dir * at, at, (v.fov.x + v.fov.y) / pc.march_width);
    } else if (pc.step_offset == VIPER_CLOUDS_OFFSET_FIXED) {
        // gl_FragCoord is the same in both eyes, so they share it.
        offset = hash_unit(uvec3(gl_FragCoord.xy, 0u));
    }
    CloudMarch cloud = march_clouds(t0, t0 + length_m, dot(dir, v.eye_up.xyz), pc.samples, 0.5 + offset);
    if (cloud.transmittance >= 1.0) {
        return;
    }

    // Haze up to the cloud's mean distance: the cloud is seen through it, and
    // what the cloud hides is seen without it (the scene's own haze, in front of the cloud, stays).
    vec4 ap = aerial_perspective(dir * cloud.distance);
    vec3 haze = ap.rgb * frame.sun_illum.rgb;
    vec3 radiance = cloud.light * ap.a + haze * (1.0 - cloud.transmittance);
    // Fade out towards the range limit, so the layer's edge never pops.
    float fade = 1.0 - smoothstep(0.6, 1.0, cloud.distance / MAX_RANGE_M);
    radiance *= fade;
    float transmittance = mix(1.0, cloud.transmittance, fade);
    out_march = vec4(min(radiance * exposure.pre_exposure, vec3(HDR_MAX)), transmittance);
}
