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
//
// Without layered clouds one shader does (clouds_march.frag). With them there are three passes, each
// with little code, or the sheets would slow the cumulus down by half: the sheets in front of the
// cumulus on each ray (SHEETS_BEFORE), the cumulus (CUMULUS, AFTER_SHEETS), the sheets behind it
// (SHEETS_BEHIND). Each reads what the one before it wrote and lays its clouds behind that.
//
// With the far view (clouds_far.glsl) the eyes march the cumulus only as far as it begins (NEAR).
// Then comes the far view itself (FAR_VIEW), where they leave something to see of it, and a last
// step lays it behind (FAR_BEHIND), with the sheets behind that if there are any.
#include "clouds.glsl"
#define CLOUDS_BASE_M pc.layer.x
#define CLOUDS_SHAPE_M pc.layer.z
#include "clouds_field.glsl"
#include "clouds_ray.h"
#if defined(SHEETS_BEFORE) || defined(SHEETS_BEHIND)
#define SHEETS 1
#endif
#if defined(SHEETS) || defined(AFTER_SHEETS) || defined(FAR_VIEW)
#define SHADED 1  // in the shade of layered clouds, if there are any
#include "clouds_sheets.h"
#endif
#include "clouds_upsample.h"

layout(set = 1, binding = 4) uniform sampler3D open_volume;
layout(set = 1, binding = 5) uniform sampler3D sun_depth;
layout(set = 1, binding = 6) uniform sampler2DArray scene_depth;  // resolved, full size

layout(set = 1, binding = 10) uniform sampler3D lanes;
#if defined(AFTER_SHEETS) || defined(SHEETS_BEHIND) || defined(FAR_VIEW) || defined(FAR_BEHIND)
layout(set = 1, binding = 7) uniform sampler2DArray before_image;
layout(set = 1, binding = 8) uniform sampler2DArray before_distance;
#endif

#if defined(FAR_VIEW) || defined(FAR_BEHIND)
#include "clouds_far.glsl"
#endif
#ifdef FAR_BEHIND
layout(set = 1, binding = 9) uniform sampler2DArray far_image;
layout(set = 1, binding = 13) uniform sampler2DArray far_distance;
#endif

layout(location = 0) in vec2 in_ndc;
layout(location = 1) flat in vec3 from_sky;     // light from the open sky
layout(location = 2) flat in vec3 from_ground;  // and from the ground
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
#ifdef SHADED
#define sun_share frame.cloud_light_under[LAYER_CUMULUS].x  // what sheets above leave of it
#else
const float sun_share = 1.0;
#endif

vec3 open_sunlight(float t) {
    vec3 p = ray_eye + ray_dir * t;
    float r = length(p);
    return frame.sun_illum.rgb * sun_transmittance(r * 1e-3, dot(p, frame.sun_dir.xyz) / r);
}

vec3 cloud_sunlight(float t) {
    return sun_share * open_sunlight(t);
}

#if defined(CLOUD_LAB)
#include "clouds_lab_march.glsl"
#elif defined(CLOUD_WEATHER)
#include "clouds_weather_march.glsl"
#endif

// Radiance rgb and transmittance of what is in front, over which each cloud farther on is laid.
vec4 front = vec4(0.0, 0.0, 0.0, 1.0);
float farthest = 0.0;

// Lays a cloud behind what is in front of it: seen through the haze up to its mean distance, while
// what it hides is seen without that (the scene's own haze, in front of the cloud, stays). It fades
// out towards `range`, so that its edge never pops.
void lay(vec3 light, float transmittance, float distance, float last, float range) {
    vec4 ap = aerial_perspective(ray_dir * distance);
    vec3 haze = ap.rgb * frame.sun_illum.rgb;
#ifdef CLOUD_WEATHER
    float whole = veiled.reach.y / veiled.reach.x;
#else
    const float whole = 0.6;
#endif
    float fade = 1.0 - smoothstep(whole, 1.0, distance / range);
    front.rgb += front.a * fade * (light * ap.a + haze * (1.0 - transmittance));
    front.a *= mix(1.0, transmittance, fade);
    farthest = max(farthest, last);
}

#ifdef SHADED
float sheet_amount(int kind) {
    return frame.cloud_sheets[kind / 4][kind % 4];
}

// Light from the sky under sheets that leave `shade` of the `sun`: less from beyond them, and what
// they scatter.
vec3 shaded_sky(vec3 from_sky, vec3 sun, vec2 shade) {
    return from_sky * (0.3 + 0.7 * (shade.x + shade.y)) + sun * (2.0 * max(frame.cloud_sun.z, 0.0) * shade.y);
}

#endif

#ifdef SHEETS
void lay_sheet(int kind, CloudRay ray, vec3 from_sky, vec3 from_ground, float surface) {
    float base = SHEET_BASE_M[kind];
    float top = base + SHEET_THICK_M[kind];
    float amount = sheet_amount(kind);
    vec2 piece = shell_first_piece(ray.centre - ray.eye.z, ray.eye.z, ray.climb, base, top);
    float end = min(min(piece.y, surface), SHEET_RANGE_M[kind]);
    if (amount <= 0.0 || end <= piece.x) {
        return;
    }
    vec2 shade = frame.cloud_light_under[kind + (kind >= LAYER_CUMULUS ? 1 : 0)].xy;
    vec3 sun = open_sunlight(piece.x);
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

#ifdef FAR_BEHIND
// Lays the far view behind what is in front, for a pixel whose surface is `surface` metres away. Its
// four pixels around count by how well theirs fits that, as in the upsample.
void lay_far(vec3 dir, float surface) {
    if (surface <= VIPER_CLOUDS_FAR_M || front.a <= 0.01) {
        return;
    }
    vec3 place = far_place(dir * mat3(far.axes), far.shape.x);
    vec2 at = place.xy * far.shape.y - 0.5;
    ivec2 corner = ivec2(floor(at));
    vec2 part = at - vec2(corner);
    ivec2 last = ivec2(far.shape.y) - 1;
    vec4 sum = vec4(0.0);
    float weights = 0.0;
    float reach = 0.0;
    for (int k = 0; k < 4; ++k) {
        ivec2 o = ivec2(k & 1, k >> 1);
        ivec3 p = ivec3(clamp(corner + o, ivec2(0), last), 0);
        vec2 d = texelFetch(far_distance, p, 0).rg;
        float cloud = abs(d.g);
        if (d.r < 0.0 || cloud > surface) {
            continue;  // nothing there, or behind this pixel's surface
        }
        vec2 b = mix(1.0 - part, part, vec2(o));
        float w = b.x * b.y * (0.001 + smooth_fit(d.r, cloud, surface, cloud));
        sum += w * texelFetch(far_image, p, 0);
        weights += w;
        reach = max(reach, cloud);
    }
    if (weights <= 0.0) {
        return;
    }
    sum /= weights;
    if (sum.a > 0.998) {
        return;  // all but clear: the upsample is quicker without cloud
    }
    front.rgb += front.a * sum.rgb / exposure.pre_exposure;
    front.a *= sum.a;
    farthest = max(farthest, reach);
}
#endif

#ifdef FAR_VIEW
// What the eyes see in a direction beyond where the far view begins: the nearest surface there.
// Below 0 if there is nothing to see: outside their images, behind the cockpit or a near ridge, or
// behind near clouds.
float far_surface(vec3 dir) {
    float nearest = -1.0;
    vec2 left_before = vec2(0.0);
    int eyes = int(frame.params.y);
    ivec2 size = textureSize(before_image, 0).xy;
    for (int eye = 0; eye < eyes; ++eye) {
        ViewData v = frame.views[eye];
        vec3 d = dir * mat3(v.cam_to_ecef);
        if (d.z <= 0.0) {
            continue;
        }
        vec4 f = v.fov;
        vec2 ndc = (d.xy / d.z - 0.5 * vec2(f.y - f.x, f.w - f.z)) / (0.5 * vec2(f.x + f.y, f.z + f.w));
        if (any(greaterThan(abs(ndc), vec2(1.01)))) {
            continue;
        }
        // What lies in this very direction: the march pixels around it may all have stopped at a ridge beside it.
        ivec2 full = textureSize(scene_depth, 0).xy;
        ivec3 pixel = ivec3(clamp(ivec2((ndc * 0.5 + 0.5) * vec2(full)), ivec2(0), full - 1), eye);
        float depth = texelFetch(scene_depth, pixel, 0).r;
        float here = depth < 1.0 ? surface_distance(depth, ray_scale(v, ndc)) : 0.0;
        if (pc.layer.w > 0.0) {
            ndc.x = ndc_to_march(ndc.x, -f.x, f.y);
            ndc.y = ndc_to_march(ndc.y, -f.z, f.w);
        }
        vec2 at = (ndc * 0.5 + 0.5) * vec2(size) - 0.5;
        ivec2 corner = ivec2(floor(at));
        vec2 part = at - vec2(corner);
        for (int k = 0; k < 4; ++k) {
            ivec2 o = ivec2(k & 1, k >> 1);
            ivec3 p = ivec3(clamp(corner + o, ivec2(0), size - 1), eye);
            float surface = texelFetch(before_distance, p, 0).r;
            float left = texelFetch(before_image, p, 0).a;
            if (surface > VIPER_CLOUDS_FAR_M && left > 0.01) {
                vec2 b = mix(1.0 - part, part, vec2(o));
                left_before += (b.x * b.y + 1.0e-4) * vec2(left, 1.0);
                surface = here > VIPER_CLOUDS_FAR_M ? here : surface;
                nearest = nearest < 0.0 ? surface : min(nearest, surface);
            }
        }
    }
#ifdef CLOUD_WEATHER
    weather_left_before = left_before.y > 0.0 ? left_before.x / left_before.y : 1.0;
#endif
    return nearest;
}
#endif

void main() {
    ViewData v = frame.views[gl_ViewIndex];
#ifdef FAR_VIEW
    // From the first eye: the others are too close by to matter so far out.
    vec3 dir = far_ray((floor(gl_FragCoord.xy) * float(VIPER_CLOUDS_FAR_APART) + far.turn.xy + 0.5) / far.shape.y);
    float surface = far_surface(dir);
    out_march = vec4(0.0, 0.0, 0.0, 1.0);
    out_distance = vec2(surface, 0.0);
    if (surface < 0.0) {
        return;
    }
#else
    vec2 ndc = in_ndc;
    if (pc.layer.w > 0.0) {
        ndc.x = march_to_ndc(in_ndc.x, -v.fov.x, v.fov.y);
        ndc.y = march_to_ndc(in_ndc.y, -v.fov.z, v.fov.w);
    }
    vec3 dir = view_ray(v, ndc);
    float scale = ray_scale(v, ndc);

#if defined(AFTER_SHEETS) || defined(SHEETS_BEHIND) || defined(FAR_BEHIND)
    ivec3 here = ivec3(gl_FragCoord.xy, gl_ViewIndex);
    out_march = texelFetch(before_image, here, 0);
    out_distance = texelFetch(before_distance, here, 0).rg;
    if (out_march.a <= 0.01) {
        return;  // it hides all that is behind
    }
    float surface = out_distance.r;
#if defined(SHEETS) || defined(FAR_BEHIND)
    front = vec4(out_march.rgb / exposure.pre_exposure, out_march.a);
    farthest = out_distance.g;
#endif
#ifdef FAR_BEHIND
    lay_far(dir, surface);
#endif
#else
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
#endif
#endif

#if !defined(FAR_BEHIND) || defined(SHEETS)
    float base = pc.layer.x;
    float climb = dot(dir, v.eye_up.xyz);
    float planet = bottom_radius() * 1000.0;
    vec2 piece = shell_first_piece(planet, v.eye_up.w, climb, base - CLOUD_BELOW_M,
                                   base + pc.layer.y + CLOUD_ABOVE_M);
    #ifdef CLOUD_WEATHER
    float range = veiled.reach.x;
#else
    const float range = MAX_RANGE_M;
#endif
    float end = min(min(piece.y, surface), range);
#if defined(FAR_VIEW)
    piece.x = max(piece.x, VIPER_CLOUDS_FAR_M);
#elif defined(NEAR)
    end = min(end, VIPER_CLOUDS_FAR_M);
#endif
#ifndef SHEETS
    if (end <= piece.x) {
        return;
    }
    if (frame.mist.x > 0.0) {
        // No farther than one sees through the mist: under dark cloud the bright sky behind shows through more
        // of it.
        float hidden = 0.015 * (1.0 - frame.cloud_north.w) * frame.cloud_east.w;
        float seen = piece.x;
        if (aerial_perspective(dir * seen).a < hidden) {
            return;
        }
        for (int i = 0; i < 4 && aerial_perspective(dir * end).a < hidden; ++i) {
            float middle = 0.5 * (seen + end);
            if (aerial_perspective(dir * middle).a < hidden) {
                end = middle;
            } else {
                seen = middle;
            }
        }
    }
#endif

    CloudRay ray;
    ray.eye = vec3(v.cloud_eye.xy, v.eye_up.w);
    ray.offset = v.cloud_eye.zw;
    ray.along = vec2(dot(dir, frame.cloud_east.xyz), dot(dir, frame.cloud_north.xyz));
    ray.climb = climb;
    ray.centre = planet + v.eye_up.w;
#ifdef FAR_VIEW
    ray.spread = 2.0 * far.shape.x / far.shape.y;
#else
    ray.spread =
        (pc.layer.w > 0.0 ? atan(v.fov.x) + atan(v.fov.y) : v.fov.x + v.fov.y) / pc.march_width;
#endif
    ray_dir = dir;
    ray_eye = v.eye_up.xyz * ray.centre;

#ifdef SHEETS
    // In the order the ray meets them: the one around the eye, down from there, then up.
    int under = 0;
    for (int layer = 0; layer < LAYERS; ++layer) {
        float from = layer == LAYER_CUMULUS ? base - CLOUD_BELOW_M
                                            : SHEET_BASE_M[layer - (layer > LAYER_CUMULUS ? 1 : 0)];
        under += from < v.eye_up.w ? 1 : 0;
    }
#ifdef SHEETS_BEFORE
    bool turn = true;
#else
    bool turn = false;
#endif
    for (int i = 0; i < LAYERS && front.a > 0.01; ++i) {
        int layer = i < under ? under - 1 - i : i;
        if (layer == LAYER_CUMULUS) {
            turn = !turn;
        } else if (turn) {
            lay_sheet(layer - (layer > LAYER_CUMULUS ? 1 : 0), ray, from_sky, from_ground, surface);
        }
    }
#else
    CloudQuality quality =
        CloudQuality(pc.step, pc.growth, pc.sun_samples, pc.sun_reach, pc.detail, pc.sun_detail, pc.calm);
    CloudLight light;
    light.to_sun = frame.cloud_sun.xyz;
    light.phase = cloud_phase(dot(dir, frame.sun_dir.xyz));
    light.from_sky = from_sky;
    light.from_ground = from_ground;
    light.glow_fade = pc.glow_fade;
#ifdef SHADED
    light.from_sky =
        shaded_sky(from_sky, open_sunlight(piece.x), frame.cloud_light_under[LAYER_CUMULUS].xy);
#endif
#if defined(CLOUD_LAB)
    CloudMarch cloud = lab_march(ray, light, piece.x, end);
#elif defined(CLOUD_WEATHER)
    // Its shreds take more looks than round heads, and far sheets seen from the side the most: with too few
    // they flicker.
#ifdef FAR_VIEW
    CloudMarch cloud = weather_march(ray, light, piece.x, end, 4 * pc.samples);
#else
    CloudMarch cloud = weather_march(ray, light, piece.x, end, 7 * pc.samples / 4);
#endif
#else
    CloudMarch cloud = march_clouds(ray, light, quality, base, pc.layer.y, piece.x, end, pc.samples);
#endif
#ifdef AFTER_SHEETS
    // Read again, not kept: what a ray holds on to while it marches costs time at every step.
    front = texelFetch(before_image, here, 0);
    front.rgb /= exposure.pre_exposure;
    farthest = texelFetch(before_distance, here, 0).g;
#endif
    if (cloud.transmittance < 1.0) {
#ifdef FAR_VIEW
        cloud.farthest = cloud.distance;  // where it is found again in the next frame
#endif
        lay(cloud.light, cloud.transmittance, cloud.distance, cloud.farthest, range);
    }
#endif
#endif  // !FAR_BEHIND || SHEETS
    if (front.a >= 1.0) {
        return;
    }
    out_distance.g = farthest;
    out_march = vec4(min(front.rgb * exposure.pre_exposure, vec3(HDR_MAX)), front.a);
}

#endif
