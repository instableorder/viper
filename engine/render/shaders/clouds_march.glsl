#ifndef VIPER_CLOUDS_MARCH_GLSL
#define VIPER_CLOUDS_MARCH_GLSL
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
#ifdef CLOUD_SHEETS
#include "clouds_sheets.h"
#endif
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
#ifdef CLOUD_SHEETS
float sun_share = 1.0;  // what sheets above leave of the sunlight
#else
const float sun_share = 1.0;
#endif

vec3 cloud_sunlight(float t) {
    vec3 p = ray_eye + ray_dir * t;
    float r = length(p);
    return frame.sun_illum.rgb *
           (sun_share * sun_transmittance(r * 1e-3, dot(p, frame.sun_dir.xyz) / r));
}

// Radiance rgb and transmittance of what is in front, over which each cloud farther on is laid.
vec4 front = vec4(0.0, 0.0, 0.0, 1.0);
float farthest = 0.0;

// Lays a cloud behind what is in front of it: seen through the haze up to its mean distance, while
// what it hides is seen without that (the scene's own haze, in front of the cloud, stays). It fades
// out towards `range`, so that its edge never pops.
void lay(vec3 light, float transmittance, float distance, float last, float range) {
    vec4 ap = aerial_perspective(ray_dir * distance);
    vec3 haze = ap.rgb * frame.sun_illum.rgb;
    float fade = 1.0 - smoothstep(0.6, 1.0, distance / range);
    front.rgb += front.a * fade * (light * ap.a + haze * (1.0 - transmittance));
    front.a *= mix(1.0, transmittance, fade);
    farthest = max(farthest, last);
}

#ifdef CLOUD_SHEETS
float sheet_amount(int kind) {
    return frame.cloud_sheets[kind / 4][kind % 4];
}

// What the sheets above a height leave of the sunlight: x straight on, y scattered about, both over
// that on a level surface above them. From how much there is on the whole, not from what is overhead.
vec2 sheets_shade(float height) {
    vec2 left = vec2(1.0, 0.0);
    for (int kind = 0; kind < VIPER_CLOUDS_SHEETS; ++kind) {
        float amount = sheet_amount(kind);
        if (amount > 0.0 && SHEET_BASE_M[kind] > height) {
            float cover = smoothstep(0.1, 0.9, amount);
            float depth = 0.6 * SHEET_DEPTH[kind];
            float straight = mix(1.0, exp(-0.35 * depth / max(frame.cloud_sun.z, 0.1)), cover);
            float all = mix(1.0, sheet_diffuse(depth), cover);
            left = vec2(left.x * straight, left.x * max(all - straight, 0.0) + left.y * all);
        }
    }
    return left;
}

// Light from the sky under sheets that leave `shade` of the `sun`: less from beyond them, and what
// they scatter.
vec3 shaded_sky(vec3 from_sky, vec3 sun, vec2 shade) {
    return from_sky * (0.3 + 0.7 * (shade.x + shade.y)) + sun * (2.0 * max(frame.cloud_sun.z, 0.0) * shade.y);
}

void lay_sheet(int kind, CloudRay ray, vec3 from_sky, vec3 from_ground, float surface) {
    float base = SHEET_BASE_M[kind];
    float top = base + SHEET_THICK_M[kind];
    float amount = sheet_amount(kind);
    vec2 piece = shell_first_piece(ray.centre - ray.eye.z, ray.eye.z, ray.climb, base, top);
    float end = min(min(piece.y, surface), SHEET_RANGE_M[kind]);
    if (amount <= 0.0 || end <= piece.x) {
        return;
    }
    vec2 shade = sheets_shade(top);
    vec3 sun = cloud_sunlight(piece.x);
    SheetLight light;
    light.sun = sun * shade.x;
    light.from_sky = shaded_sky(from_sky, sun, shade);
    light.from_ground = from_ground;
    light.to_sun = frame.cloud_sun.xyz;
    light.sun_height = frame.cloud_sun.z;
    light.towards = dot(ray_dir, frame.sun_dir.xyz);
    SheetMarch sheet = march_sheet(kind, ray, light, amount, piece.x, end);
    if (sheet.transmittance < 1.0) {
        lay(sheet.light, sheet.transmittance, sheet.distance, sheet.farthest, SHEET_RANGE_M[kind]);
    }
}
#endif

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
#ifndef CLOUD_SHEETS
    if (end <= piece.x) {
        return;
    }
#endif

    CloudRay ray;
    ray.eye = vec3(v.cloud_eye.xy, v.eye_up.w);
    ray.offset = v.cloud_eye.zw;
    ray.along = vec2(dot(dir, frame.cloud_east.xyz), dot(dir, frame.cloud_north.xyz));
    ray.climb = climb;
    ray.centre = planet + v.eye_up.w;
    ray.spread =
        (pc.layer.w > 0.0 ? atan(v.fov.x) + atan(v.fov.y) : v.fov.x + v.fov.y) / pc.march_width;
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
#ifdef CLOUD_SHEETS
    // The ground lies in their shade, too.
    vec2 on_ground = sheets_shade(0.0);
    light.from_ground *= on_ground.x + on_ground.y;
    vec3 from_sky = light.from_sky;
    vec2 shade = sheets_shade(base + pc.layer.y);
    light.from_sky = shaded_sky(from_sky, cloud_sunlight(piece.x), shade);
    sun_share = shade.x;
    // In the order the ray meets them: the one around the eye, down from there, then up.
    int under = 0;
    for (int layer = 0; layer < LAYERS; ++layer) {
        float from = layer == LAYER_CUMULUS ? base - CLOUD_BELOW_M
                                            : SHEET_BASE_M[layer - (layer > LAYER_CUMULUS ? 1 : 0)];
        under += from < v.eye_up.w ? 1 : 0;
    }
    for (int i = 0; i < LAYERS && front.a > 0.01; ++i) {
        int layer = i < under ? under - 1 - i : i;
        if (layer != LAYER_CUMULUS) {
            float share = sun_share;
            sun_share = 1.0;
            lay_sheet(layer - (layer > LAYER_CUMULUS ? 1 : 0), ray, from_sky, light.from_ground, surface);
            sun_share = share;
            continue;
        }
#else
    {
#endif
        vec2 skirt_piece = shell_first_piece(planet, v.eye_up.w, climb, base - SKIRT_BELOW_M,
                                             base - SKIRT_BELOW_M + SKIRT_THICK_M);
        float skirt_end = min(min(skirt_piece.y, surface), MAX_RANGE_M);
        // From below it lies in front of the clouds, from above behind their heads.
        bool skirt_first = v.eye_up.w < base - SKIRT_BELOW_M + SKIRT_THICK_M;
        for (int turn = 0; turn < 2; ++turn) {
            if ((turn == 0) == skirt_first && skirt_end > skirt_piece.x && front.a > 0.02) {
                CloudMarch skirt = march_skirt(ray, light, quality, base, skirt_piece.x, skirt_end);
                if (skirt.transmittance < 1.0) {
                    lay(skirt.light, skirt.transmittance, skirt.distance, skirt.farthest, MAX_RANGE_M);
                }
            }
            if (turn == 1 || end <= piece.x) {
                continue;
            }
            CloudMarch cloud =
                march_clouds(ray, light, quality, base, pc.layer.y, piece.x, end, pc.samples);
            if (cloud.transmittance < 1.0) {
                lay(cloud.light, cloud.transmittance, cloud.distance, cloud.farthest, MAX_RANGE_M);
            }
        }
    }
    if (front.a >= 1.0) {
        return;
    }
    out_distance.g = farthest;
    out_march = vec4(min(front.rgb * exposure.pre_exposure, vec3(HDR_MAX)), front.a);
}

#endif
