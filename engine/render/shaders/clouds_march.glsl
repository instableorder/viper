#ifndef VIPER_CLOUDS_MARCH_GLSL
#define VIPER_CLOUDS_MARCH_GLSL
// The cloud march (src/clouds_pass.hpp), at the march resolution: one ray per
// pixel through the clouds' layer, from the eye to the scene's surface or the
// layer's far side, in the multiview path (one pass for every eye). The steps
// are weather_march (clouds_weather_march.glsl); here is what they read.
//
// Writes the march image, the whole interface to the next stage:
//   location 0   rgb the clouds' in-scattered radiance along the ray, haze
//                applied, scaled by the pre-exposure; a the transmittance
//   location 1   r the distance along the ray to the surface the march stopped at; g where the last
//                cloud on it ends, 0 without any
//
// With the far view (clouds_far.glsl) the eyes march only as far as it begins (NEAR). Then comes the
// far view itself (FAR_VIEW), where they leave something to see of it.
//
// In a headset (SHARED) each eye marches only up to VIPER_CLOUDS_SHARED_M. From there to the far view
// one march does for both (SHARED_VIEW).
#include "clouds.glsl"
#define CLOUDS_BASE_M pc.layer.x
#include "clouds_upsample.h"

// The weather's volumes (src/clouds_around.hpp).
layout(set = 1, binding = 0) uniform sampler3D shape_volume;
layout(set = 1, binding = 2) uniform sampler3D detail_volume;
layout(set = 1, binding = 4) uniform sampler3D open_volume;
layout(set = 1, binding = 5) uniform sampler3D sun_depth;
layout(set = 1, binding = 6) uniform sampler2DArray scene_depth;  // resolved, full size

layout(set = 1, binding = 10) uniform sampler3D lanes;
#include "clouds_rays.glsl"
#if defined(FAR_VIEW) || defined(SHARED_VIEW)
layout(set = 1, binding = 7) uniform sampler2DArray before_image;
layout(set = 1, binding = 8) uniform sampler2DArray before_distance;
#include "clouds_far.glsl"
#endif

#ifdef FAR_VIEW
layout(set = 2, binding = 0, rgba16f) uniform writeonly image2DArray to_march;
layout(set = 2, binding = 1, rg32f) uniform writeonly image2DArray to_distance;
vec3 from_sky;
vec3 from_ground;
vec4 out_march;
vec2 out_distance;
#else
layout(location = 0) in vec2 in_ndc;
layout(location = 1) flat in vec3 from_sky;     // light from the open sky
layout(location = 2) flat in vec3 from_ground;  // and from the ground
layout(location = 0) out vec4 out_march;
layout(location = 1) out vec2 out_distance;
#endif

// The stretch of a ray that is marched here, from the eye (m).
#if defined(FAR_VIEW)
const vec2 STRETCH = vec2(VIPER_CLOUDS_FAR_M, 1.0e9);
#elif defined(SHARED_VIEW)
const vec2 STRETCH = vec2(VIPER_CLOUDS_SHARED_M, VIPER_CLOUDS_FAR_M);
#elif defined(NEAR) && defined(SHARED)
const vec2 STRETCH = vec2(0.0, VIPER_CLOUDS_SHARED_M);
#elif defined(NEAR)
const vec2 STRETCH = vec2(0.0, VIPER_CLOUDS_FAR_M);
#else
const vec2 STRETCH = vec2(0.0, 1.0e9);
#endif

// The ray being marched.
vec3 ray_dir;
vec3 ray_eye;  // the eye from the planet's centre, m

// Sunlight on a surface facing the sun `t` metres along the ray, without clouds.
vec3 cloud_sunlight(float t) {
    vec3 p = ray_eye + ray_dir * t;
    float r = length(p);
    return frame.sun_illum.rgb * sun_transmittance(r * 1e-3, dot(p, frame.sun_dir.xyz) / r);
}

#include "clouds_weather_march.glsl"

#if defined(FAR_VIEW) || defined(SHARED_VIEW)
// What the eyes see in a direction beyond where this stretch begins: the nearest surface there.
// Below 0 if there is nothing to see: outside their images, behind the cockpit or a near ridge, or
// behind the clouds before that.
float surface_beyond(vec3 dir) {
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
        int layer = eye;
#ifdef SHARED
        at = shared_place(dir) * vec2(size) - 0.5;
        layer = 0;
#endif
        ivec2 corner = ivec2(floor(at));
        vec2 part = at - vec2(corner);
        for (int k = 0; k < 4; ++k) {
            ivec2 o = ivec2(k & 1, k >> 1);
            ivec3 p = ivec3(clamp(corner + o, ivec2(0), size - 1), layer);
            vec2 before = texelFetch(before_distance, p, 0).rg;
            float surface = before.r;
            float left = texelFetch(before_image, p, 0).a;
            if (surface > STRETCH.x && left > 0.01) {
                vec2 b = mix(1.0 - part, part, vec2(o));
                // Only in a cloud that goes on from there. Behind the rim of one that has ended long before another
                // cloud would shine in a bright line along it.
                float ended = weather_glow_gap(max(STRETCH.x - before.g, 0.0));
                left_before += (b.x * b.y + 1.0e-4) * vec2(pow(left, 1.0 - ended), 1.0);
                surface = here > STRETCH.x ? here : surface;
                nearest = nearest < 0.0 ? surface : min(nearest, surface);
            }
        }
    }
    weather_left_before = left_before.y > 0.0 ? left_before.x / left_before.y : 1.0;
    return nearest;
}
#endif

void march() {
    ViewData v = frame.views[gl_ViewIndex];
#if defined(FAR_VIEW) || defined(SHARED_VIEW)
    // From the first eye: the others are too close by to matter so far out.
#ifdef FAR_VIEW
    vec3 dir = far_ray((vec2(gl_GlobalInvocationID.xy) * float(VIPER_CLOUDS_FAR_APART) + far.turn.xy + 0.5) / far.shape.y);
#else
    vec3 dir = shared_ray(in_ndc * 0.5 + 0.5);
#endif
    ray_dir = dir;
    float surface = surface_beyond(dir);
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

    // Nearest depth under the pixel: the march stops at the closest surface in
    // its footprint, and the upsample takes the pixel only where that fits.
    ivec2 full = textureSize(scene_depth, 0).xy;
    ivec2 centre_px = ivec2((ndc * 0.5 + 0.5) * vec2(full));
    // Full-size pixels per march pixel, along each axis.
    ivec2 span = clamp(ivec2(ceil(fwidth(ndc) * 0.5 * vec2(full))), ivec2(1), ivec2(12));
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

    float base = pc.layer.x;
    float climb = dot(dir, v.eye_up.xyz);
    float planet = bottom_radius() * 1000.0;
    vec2 piece = shell_first_piece(planet, v.eye_up.w, climb, base + pc.layer.z - CLOUD_BELOW_M,
                                   base + pc.layer.y + CLOUD_ABOVE_M);
    float range = veiled.reach.x;
    float end = min(min(min(piece.y, surface), range), STRETCH.y);
    piece.x = max(piece.x, STRETCH.x);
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

    CloudRay ray;
    ray.eye = vec3(v.cloud_eye.xy, v.eye_up.w);
    ray.offset = v.cloud_eye.zw;
    ray.along = vec2(dot(dir, frame.cloud_east.xyz), dot(dir, frame.cloud_north.xyz));
    ray.climb = climb;
    ray.centre = planet + v.eye_up.w;
    ray.curve = 1.0 / ray.centre;
#if defined(FAR_VIEW)
    ray.spread = 2.0 * far.shape.x / far.shape.y;
#elif defined(SHARED_VIEW)
    ray.spread = (far.shared_edges.z - far.shared_edges.x) / pc.march_width;
#else
    ray.spread =
        (pc.layer.w > 0.0 ? atan(v.fov.x) + atan(v.fov.y) : v.fov.x + v.fov.y) / pc.march_width;
#endif
    ray_dir = dir;
    ray_eye = v.eye_up.xyz * ray.centre;

    CloudLight light;
    light.to_sun = frame.cloud_sun.xyz;
    light.phase = cloud_phase(dot(dir, frame.sun_dir.xyz));
    light.from_sky = from_sky;
    light.from_ground = from_ground;
    // Its shreds take more looks than round heads, and far sheets seen from the side the most: with too few
    // they flicker.
#ifdef FAR_VIEW
    CloudMarch cloud = weather_march(ray, light, piece.x, end, pc.samples);
#else
    CloudMarch cloud = weather_march(ray, light, piece.x, end, 7 * pc.samples / 4);
#endif
    // It fades out towards the end of its range, so that its edge never pops.
    float fade = 1.0 - smoothstep(veiled.reach.y, veiled.reach.x, cloud.distance);
    float through = mix(1.0, cloud.transmittance, fade);
    if (through >= 1.0) {
        return;
    }
    // Seen through the haze up to its mean distance, while what it hides is seen without that (the scene's own haze, in
    // front of the cloud, stays).
    vec4 ap = aerial_perspective(dir * cloud.distance);
    vec3 seen = fade * (cloud.light * ap.a + ap.rgb * frame.sun_illum.rgb * (1.0 - cloud.transmittance));
    out_march = vec4(min(seen * exposure.pre_exposure, vec3(HDR_MAX)), through);
#ifdef FAR_VIEW
    out_distance.g = cloud.distance;  // where it is found again in the next frame
#else
    out_distance.g = cloud.farthest;
#endif
}

#ifdef FAR_VIEW
#include "clouds_veil_ray.glsl"

// The veils of ice over the eye, behind all other clouds. For each pixel of an eye in each frame they took up to half of the
// last step.
void lay_veils() {
    if (out_distance.r < NO_SURFACE || out_march.a < 0.004) {
        return;  // no sky there, or it is hidden
    }
    ViewData v = frame.views[0];
    CloudRay ray = veil_ray(v, ray_dir);
    float pixel = 2.0 * far.shape.x / far.shape.y;
    for (int i = VIPER_VEILS - 1; i >= 0; --i) {  // the lowest first
        float t;
        vec4 veil = veil_on_ray(i, true, ray, v, ray_dir, pixel, NO_SURFACE, from_sky, from_ground, t);
        out_march = vec4(out_march.rgb + out_march.a * veil.rgb, out_march.a * veil.a);
        out_distance.g = out_distance.g > 0.0 ? out_distance.g : t;
    }
    out_march.rgb = min(out_march.rgb, vec3(HDR_MAX));
}
#endif

#ifdef FAR_VIEW
void main() {
    if (any(greaterThanEqual(gl_GlobalInvocationID.xy, uvec2(imageSize(to_march).xy)))) {
        return;
    }
    vec3 up = frame.views[0].eye_up.xyz;
    from_sky = 2.0 * sky_irradiance_at(up);  // as in clouds_march.vert
    from_ground = 1.5 * sky_irradiance_at(-up);
    march();
    lay_veils();
    ivec3 here = ivec3(gl_GlobalInvocationID.xy, 0);
    imageStore(to_march, here, out_march);
    imageStore(to_distance, here, vec4(out_distance, 0.0, 0.0));
#ifdef RAYS
    rays_store(VIPER_RAYS_FAR, 0, here.xy, ivec2(1));
#endif
}
#else
void main() {
#ifdef RAYS
    ivec2 covers = max(ivec2(fwidth(gl_FragCoord.xy) + 0.5), ivec2(1));
#endif
    march();
#if defined(RAYS) && defined(SHARED_VIEW)
    rays_store(VIPER_RAYS_SHARED, 0, ivec2(gl_FragCoord.xy), covers);
#elif defined(RAYS)
    rays_store(VIPER_RAYS_NEAR, gl_ViewIndex, ivec2(gl_FragCoord.xy), covers);
#endif
}
#endif

#endif
