#version 460
#extension GL_GOOGLE_include_directive : require
// The cloud upsample (src/clouds_pass.hpp): the smoothed march image to the scene
// target's size, depth-aware. Each pixel takes the four nearest march pixels
// weighted bilinearly and by how well the distance the march stopped at agrees
// with this pixel's own depth, so clouds do not leak across the edge of the
// cockpit, an aircraft or a ridge; where none of the four agrees it looks one
// march pixel further (clouds_upsample.h). Then composited into the scene colour:
// scene * transmittance + radiance, with the target's alpha (the HUD mask)
// untouched (colour write mask, set by the pipeline).
//
// With FAR the far view (clouds_far.glsl) comes behind that here, not in the march image: it is as
// fine as the eye's own pixels, and stays so. It has the veils of ice over the eye in it. Those under
// the eye, in front of all other clouds, come here, each one look at a map.
//
// With SHARED what both eyes share of near clouds (clouds_shared.frag) comes between the two.
//
// With MSAA it is drawn twice, before the samples are averaged: for those that show something, at
// the nearest one's distance, and with SKY for those that show the sky.
#include "clouds.glsl"
#include "clouds_upsample.h"
#ifdef FAR
#include "clouds_far.glsl"
layout(set = 1, binding = 7) uniform sampler2DArray far_image;  // linear
layout(set = 1, binding = 13) uniform sampler2DArray far_distance;
layout(set = 1, binding = 12) uniform sampler2DArray veil_map;
#define VEIL_MAP veil_map
#define VEIL_LIST far.veils
#include "clouds_veil_ray.glsl"
#endif

layout(set = 1, binding = 6) uniform sampler2DArray scene_depth;  // resolved, full size
layout(set = 1, binding = 10) uniform sampler2DArray behind_image;  // clouds_behind.frag
layout(set = 1,
       binding = 8) uniform sampler2DArray march_distance;        // distance the march stopped at
layout(set = 1, binding = 9) uniform sampler2DArray march_image;  // radiance rgb, transmittance
#ifdef SHARED
layout(set = 1, binding = 14) uniform sampler2DArray shared_image;
layout(set = 1, binding = 15) uniform sampler2DArray shared_distance;
#endif

layout(location = 0) in vec2 in_ndc;
#ifdef FAR
layout(location = 1) flat in uint in_layers;  // VIPER_HAS_*: the others show nothing here (clouds_tiles.vert)
#endif
layout(location = 0) out vec4 out_color;

#ifdef FAR
// Rays that end at the same ground beside each other differ by less than this.
const float FAR_ENOUGH = 0.85;

// The far view in a direction, for a pixel whose surface is `surface` metres away.
vec4 far_here(vec3 dir, float surface) {
    const vec4 none = vec4(0.0, 0.0, 0.0, 1.0);
    if (surface <= VIPER_CLOUDS_FAR_M) {
        return none;
    }
    vec2 size = vec2(far.shape.y);
    vec2 at = far_place(dir * mat3(far.axes), far.shape.x).xy * size - 0.5;
    vec2 corner = floor(at);
    vec2 part = at - corner;
    vec3 shared_corner = vec3((corner + 1.0) / size, 0.0);
    vec4 seen = textureGather(far_distance, shared_corner, 0).wzxy;
    vec4 cloud = abs(textureGather(far_distance, shared_corner, 1).wzxy);
    vec4 least = vec4(1.0e30);
    vec4 most = vec4(-1.0e30);
    vec4 sum = vec4(0.0);
    float weights = 0.0;
    bool all_fit = true;
    for (int k = 0; k < 4; ++k) {
        ivec2 o = ivec2(k & 1, k >> 1);
        if (seen[k] < 0.0 || cloud[k] > surface) {
            all_fit = false;  // nothing is known there, or it lies behind this pixel's surface
            continue;
        }
        vec4 c =
            texelFetch(far_image, ivec3(clamp(ivec2(corner) + o, ivec2(0), ivec2(size) - 1), 0), 0);
        vec2 b = mix(1.0 - part, part, vec2(o));
        float w = b.x * b.y + 1.0e-4;
        if (seen[k] < FAR_ENOUGH * surface) {
            all_fit = false;  // it ended at a ridge before that: what is behind it does not know
            w *= 1.0e-5;
        }
        sum += w * c;
        weights += w;
        least = min(least, c);
        most = max(most, c);
    }
    if (weights < 1.0e-4) {
        // None fits: beside a ridge that has moved since they were marched. A little farther away
        // some do.
        for (int y = -2; y <= 3; ++y) {
            for (int x = -2; x <= 3; ++x) {
                ivec3 p = ivec3(clamp(ivec2(corner) + ivec2(x, y), ivec2(0), ivec2(size) - 1), 0);
                vec2 there = texelFetch(far_distance, p, 0).rg;
                if (there.r < FAR_ENOUGH * surface || abs(there.g) > surface) {
                    continue;
                }
                vec2 off = vec2(x, y) - part;
                float w = 1.0 / (0.1 + dot(off, off));
                sum += w * texelFetch(far_image, p, 0);
                weights += w;
            }
        }
    }
    if (weights <= 0.0) {
        return none;
    }
    if (!all_fit || least == most) {
        return sum / weights;
    }
    // A blend of four is soft: a cubic (cubic_weights) in nine linear reads, within what they hold.
    vec4 wx = cubic_weights(part.x, 0.5);
    vec4 wy = cubic_weights(part.y, 0.5);
    vec3 x_weight = vec3(wx.x, wx.y + wx.z, wx.w);
    vec3 y_weight = vec3(wy.x, wy.y + wy.z, wy.w);
    vec3 x = vec3(corner.x - 1.0, corner.x + wx.z / x_weight.y, corner.x + 2.0) + 0.5;
    vec3 y = vec3(corner.y - 1.0, corner.y + wy.z / y_weight.y, corner.y + 2.0) + 0.5;
    sum = vec4(0.0);
    for (int k = 0; k < 9; ++k) {
        sum += x_weight[k % 3] * y_weight[k / 3] *
               textureLod(far_image, vec3(vec2(x[k % 3], y[k / 3]) / size, 0.0), 0.0);
    }
    return clamp(sum, least, most);
}
#endif

// The clouds of a march image at a place in it (0..1), a in what they leave of all that is behind, for a pixel whose surface is
// `distance_here` away. `stopped`: how far each of its pixels was marched, below 0 where no eye can see.
vec4 clouds_at(sampler2DArray image, sampler2DArray stopped, int layer, vec2 place, float distance_here) {
    ivec2 low = textureSize(image, 0).xy;
    vec2 at = place * vec2(low) - 0.5;
    ivec2 i0 = ivec2(floor(at));
    vec2 f = at - vec2(i0);

    // The four march pixels around this one: k is offset (k & 1, k >> 1). Gathered at the corner they
    // share (the sampler clamps at the edges, as below), reordered from the gather's order to k.
    vec2 corner = vec2(i0 + 1) / vec2(low);
    vec4 distances = textureGather(stopped, vec3(corner, layer), 0).wzxy;
    // No cloud as far as the four saw: the blend would leave the scene as it is. A pixel beyond
    // that may still have some, behind the edge that stopped them.
    const vec4 none = vec4(0.0, 0.0, 0.0, 1.0);
    bool empty = textureGather(image, vec3(corner, layer), 3) == vec4(1.0);
    float farthest = max(max(distances.x, distances.y), max(distances.z, distances.w));
    if (empty && (farthest >= NO_SURFACE || distance_here <= farthest ||
                  distance_fit(farthest, distance_here) > 0.5)) {
        return none;
    }
    vec4 march[4];
    for (int k = 0; k < 4; ++k) {
        march[k] = texelFetch(image, ivec3(clamp(i0 + ivec2(k & 1, k >> 1), ivec2(0), low - 1), layer), 0);
    }

    vec4 sum = vec4(0.0);
    float weights = 0.0;
    float best = 0.0;
    for (int k = 0; k < 4; ++k) {
        ivec2 d = ivec2(k & 1, k >> 1);
        float bilinear = (d.x == 1 ? f.x : 1.0 - f.x) * (d.y == 1 ? f.y : 1.0 - f.y);
        float w = distances[k] < 0.0 ? 0.0 : near_march_weight(bilinear, distances[k], distance_here);
        sum += w * march[k];
        weights += w;
        best = max(best, w);
    }
    if (best < MARCH_NONE_FITS) {
        // The four's cloud would end at the edge they stopped at: seen from inside a cloud a bright
        // line along every ridge, and from outside a gap before the cloud behind it.
        sum = vec4(0.0);
        weights = 0.0;
        for (int y = -1; y <= 2; ++y) {
            for (int x = -1; x <= 2; ++x) {
                ivec3 at_march = ivec3(clamp(i0 + ivec2(x, y), ivec2(0), low - 1), layer);
                float there = texelFetch(stopped, at_march, 0).r;
                float w = there < 0.0 ? 0.0 : wide_march_weight(float(x) - f.x, float(y) - f.y, there, distance_here);
                sum += w * texelFetch(image, at_march, 0);
                weights += w;
            }
        }
        if (weights <= 0.0) {
            return none;  // nearer than all of them: their cloud may lie behind this pixel
        }
    }
    vec4 m = sum / weights;
    if (pc.sharpen > 0.0 && best >= MARCH_NONE_FITS) {
        // A blend of four is soft. A cubic through sixteen is not, and kept within the four nearest
        // it neither rings nor takes anything from beyond an edge.
        vec4 least = min(min(march[0], march[1]), min(march[2], march[3]));
        vec4 most = max(max(march[0], march[1]), max(march[2], march[3]));
        vec4 cubic = vec4(0.0);
        vec4 wx = cubic_weights(f.x, pc.sharpen);
        vec4 wy = cubic_weights(f.y, pc.sharpen);
        for (int y = 0; y < 4; ++y) {
            for (int x = 0; x < 4; ++x) {
                ivec2 p = clamp(i0 + ivec2(x, y) - 1, ivec2(0), low - 1);
                cubic += wx[x] * wy[y] * texelFetch(image, ivec3(p, layer), 0);
            }
        }
        cubic = clamp(cubic, least, most);
        // Only where all four fit: at an edge of the scene the blend above knows better.
        vec4 fits = vec4(
            distance_fit(distances.x, distance_here), distance_fit(distances.y, distance_here),
            distance_fit(distances.z, distance_here), distance_fit(distances.w, distance_here));
        m = mix(m, cubic, smoothstep(0.3, 0.9, min(min(fits.x, fits.y), min(fits.z, fits.w))));
    }
    return m;
}

#ifdef FAR
// The veils under the eye lie in front of all clouds. Those over it are in the far view.
vec4 lay_veils(vec4 m, ViewData v, vec3 dir, float surface) {
    CloudRay ray = veil_ray(v, dir);
    float pixel = (v.fov.x + v.fov.y) / float(textureSize(scene_depth, 0).x);
    vec3 from_sky = 2.0 * sky_irradiance_at(v.eye_up.xyz);
    vec3 from_ground = 1.5 * sky_irradiance_at(-v.eye_up.xyz);
    float t;
    for (int i = VIPER_VEILS - 1; i >= 0; --i) {  // the lowest first
        vec4 veil = veil_on_ray(i, false, ray, v, dir, pixel, surface, from_sky, from_ground, t);
        m = vec4(veil.rgb + veil.a * m.rgb, veil.a * m.a);
    }
    return m;
}
#endif

// How much less of the ground is sharp behind thin cloud than there is of it.
const float BLURS = 3.0;

// Of the ground behind thin cloud only what has met no droplet is sharp. The rest has gone a few degrees aside. The sky
// looks the same either way.
vec4 blur_behind(vec4 m, float climb) {
    float down = 1.0 - smoothstep(-0.12, -0.03, climb);
    if (down <= 0.0 || m.a < 0.01 || m.a > 0.99) {
        return m;
    }
    vec4 behind = textureLod(behind_image, vec3(in_ndc * 0.5 + 0.5, gl_ViewIndex), 0.0);
    if (behind.a < 0.01) {
        return m;
    }
    float sharp = pow(m.a, 1.0 + BLURS * down);
    return vec4(m.rgb + (m.a - sharp) / behind.a * behind.rgb, sharp);
}

// What lies behind `m`, a in what that leaves of it.
vec4 before(vec4 m, vec4 behind) { return vec4(m.rgb + m.a * behind.rgb, m.a * behind.a); }

void main() {
    ViewData v = frame.views[gl_ViewIndex];
    vec3 dir = view_ray(v, in_ndc);
#ifdef SKY
    float surface = NO_SURFACE;
#else
    float depth = texelFetch(scene_depth, ivec3(gl_FragCoord.xy, gl_ViewIndex), 0).r;
    float surface = surface_distance(depth, ray_scale(v, in_ndc));
#endif
    vec2 march_ndc = in_ndc;
    if (pc.layer.w > 0.0) {
        march_ndc.x = ndc_to_march(in_ndc.x, -v.fov.x, v.fov.y);
        march_ndc.y = ndc_to_march(in_ndc.y, -v.fov.z, v.fov.w);
    }
    vec4 m = vec4(0.0, 0.0, 0.0, 1.0);
#ifdef FAR
    if ((in_layers & VIPER_HAS_NEAR) != 0u)
#endif
    {
        m = clouds_at(march_image, march_distance, gl_ViewIndex, march_ndc * 0.5 + 0.5, surface);
    }
#ifdef SHARED
    if (m.a > 0.01 && surface > VIPER_CLOUDS_SHARED_M && (in_layers & VIPER_HAS_SHARED) != 0u) {
        m = before(m, clouds_at(shared_image, shared_distance, 0, shared_place(dir), surface));
    }
#endif
#ifdef FAR
    if (m.a > 0.01) {
        if ((in_layers & VIPER_HAS_FAR) != 0u) {
            m = before(m, far_here(dir, surface));
        }
    } else {
        m.a = 0.0;  // to the far view as well: near the sun veils are so bright that a hundredth of
                    // them is white
    }
#endif
    m = blur_behind(m, dot(dir, v.eye_up.xyz));
#ifdef FAR
    if (far.reach.z > 0.0) {
        m = lay_veils(m, v, dir, surface);
    }
#endif
    if (m.a > 0.998) {
        discard;
    }
    // Premultiplied blend over the scene: radiance + scene * (1 - (1 - transmittance)).
    out_color = vec4(m.rgb, 1.0 - m.a);
}
