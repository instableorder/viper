#version 460
#extension GL_GOOGLE_include_directive : require
// The cloud march (src/clouds_pass.hpp), at the march resolution: one ray per
// pixel through the layer shell, from the eye to the scene's surface or the
// layer's far side, in the multiview path (one pass for every eye). The steps
// are march_clouds (clouds_ray.h); here is what they read.
//
// Writes the march image, the whole interface to the next stage:
//   location 0   rgb the clouds' in-scattered radiance along the ray, haze
//                applied, scaled by the pre-exposure; a the transmittance
//   location 1   r the distance along the ray to the surface the march stopped at; g where the last
//                cloud on it ends, 0 without any
#include "clouds.glsl"
#define CLOUDS_BASE_M pc.layer.x
#define CLOUDS_SHAPE_M pc.layer.z
#include "clouds_field.glsl"
#include "clouds_ray.h"
#include "clouds_upsample.h"

layout(set = 1, binding = 4) uniform sampler3D open_volume;
layout(set = 1, binding = 5) uniform sampler3D sun_depth;
layout(set = 1, binding = 6) uniform sampler2DArray scene_depth;  // resolved, full size

layout(set = 1, binding = 10) uniform sampler3D lanes;

layout(location = 0) in vec2 in_ndc;
layout(location = 0) out vec4 out_march;
layout(location = 1) out vec2 out_distance;

vec3 light_volume_at(vec3 at) {
    return vec3(at.xy / VIPER_CLOUDS_MAP_M, cloud_light_level(at.z, pc.layer.x, pc.layer.y));
}

float cloud_sun_depth(vec3 at) {
    return textureLod(sun_depth, light_volume_at(at), 0.0).r;
}

vec2 cloud_openness(vec3 at) {
    return textureLod(open_volume, light_volume_at(at), 0.0).rg;
}

// From anywhere in a cell: not mixed with its neighbours'.
float cloud_lane_read(vec3 at, float slice) {
    const float cell_m = VIPER_CLOUDS_MAP_M / float(VIPER_CLOUDS_LANE_SIZE);
    const int last = VIPER_CLOUDS_LANE_SIZE - 1;  // a power of two less one: the mask that wraps
    return texelFetch(lanes, ivec3(ivec2(floor(at.xy / cell_m)) & last, int(slice)), 0).r;
}

// The ray being marched, set before march_clouds.
vec3 ray_dir;
vec3 ray_eye;  // the eye from the planet's centre, m

vec3 cloud_sunlight(float t) {
    vec3 p = ray_eye + ray_dir * t;
    float r = length(p);
    return frame.sun_illum.rgb * sun_transmittance(r * 1e-3, dot(p, frame.sun_dir.xyz) / r);
}

void main() {
    ViewData v = frame.views[gl_ViewIndex];
    vec2 ndc = in_ndc;
    if (pc.layer.w > 0.0) {
        ndc.x = march_to_ndc(in_ndc.x, -v.fov.x, v.fov.y);
        ndc.y = march_to_ndc(in_ndc.y, -v.fov.z, v.fov.w);
    }
    vec3 dir = view_ray(v, ndc);
    float scale = ray_scale(v, ndc);

    // Nearest depth under the pixel: the march stops at the closest surface in
    // its footprint, and the upsample takes the pixel only where that fits.
    ivec2 full = textureSize(scene_depth, 0).xy;
    ivec2 centre_px = ivec2((ndc * 0.5 + 0.5) * vec2(full));
    // Full-size pixels per march pixel, along each axis.
    ivec2 span = clamp(ivec2(ceil(fwidth(ndc) * 0.5 * vec2(full))), ivec2(1), ivec2(5));
    // Depth 1 is the hidden-area mask (eye_mask.vert), no surface: it must not
    // cut the march short for the visible pixels beside it.
    float depth = 0.0;
    bool visible = false;
    for (int y = 0; y < span.y; ++y) {
        for (int x = 0; x < span.x; ++x) {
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
    out_distance = vec2(surface, 0.0);
    if (!visible) {
        return;  // nobody sees it
    }

    float base = pc.layer.x;
    float climb = dot(dir, v.eye_up.xyz);
    float planet = bottom_radius() * 1000.0;
    vec2 piece = shell_first_piece(planet, v.eye_up.w, climb, base - CLOUD_BELOW_M,
                                   base + pc.layer.y + CLOUD_ABOVE_M);
    float end = min(min(piece.y, surface), MAX_RANGE_M);
    if (end <= piece.x) {
        return;
    }

    CloudRay ray;
    ray.eye = vec3(v.cloud_eye.xy, v.eye_up.w);
    ray.offset = v.cloud_eye.zw;
    ray.along = vec2(dot(dir, frame.cloud_east.xyz), dot(dir, frame.cloud_north.xyz));
    ray.climb = climb;
    ray.centre = planet + v.eye_up.w;
    ray.spread = (pc.layer.w > 0.0 ? atan(v.fov.x) + atan(v.fov.y) : v.fov.x + v.fov.y) / pc.march_width;
    ray_dir = dir;
    ray_eye = v.eye_up.xyz * ray.centre;

    CloudLight light;
    light.to_sun = frame.cloud_sun.xyz;
    light.phase = cloud_phase(dot(dir, frame.sun_dir.xyz));
    // From a whole half of the view, where the irradiance weighs it by the angle.
    light.from_sky = 2.0 * sky_irradiance_at(v.eye_up.xyz);
    light.from_ground = 1.5 * sky_irradiance_at(-v.eye_up.xyz);

    light.glow_fade = pc.glow_fade;

    CloudQuality quality =
        CloudQuality(pc.step, pc.growth, pc.sun_samples, pc.sun_reach, pc.detail, pc.sun_detail, pc.calm);
    CloudMarch cloud =
        march_clouds(ray, light, quality, base, pc.layer.y, piece.x, end, pc.samples);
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
    out_distance.g = cloud.farthest;
    out_march = vec4(min(radiance * exposure.pre_exposure, vec3(HDR_MAX)), transmittance);
}
