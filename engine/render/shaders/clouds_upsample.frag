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
// fine as the eye's own pixels, and stays so.
#include "clouds.glsl"
#include "clouds_upsample.h"
#ifdef FAR
#include "clouds_far.glsl"
layout(set = 1, binding = 7) uniform sampler2DArray far_image;  // linear
layout(set = 1, binding = 13) uniform sampler2DArray far_distance;
#endif

layout(set = 1, binding = 6) uniform sampler2DArray scene_depth;     // resolved, full size
layout(set = 1, binding = 8) uniform sampler2DArray march_distance;  // distance the march stopped at
layout(set = 1, binding = 9) uniform sampler2DArray march_image;     // radiance rgb, transmittance

layout(location = 0) in vec2 in_ndc;
layout(location = 0) out vec4 out_color;

#ifdef FAR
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
        vec4 c = texelFetch(far_image, ivec3(clamp(ivec2(corner) + o, ivec2(0), ivec2(size) - 1), 0), 0);
        vec2 b = mix(1.0 - part, part, vec2(o));
        float w = b.x * b.y + 1.0e-4;
        sum += w * c;
        weights += w;
        least = min(least, c);
        most = max(most, c);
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

// Of the clouds near by: a in what they leave of all that is behind.
vec4 near_here(ivec2 pixel, ViewData v, out float distance_here) {
    ivec2 full = textureSize(scene_depth, 0).xy;
    ivec2 low = textureSize(march_image, 0).xy;
    vec2 march_ndc = in_ndc;
    if (pc.layer.w > 0.0) {
        march_ndc.x = ndc_to_march(in_ndc.x, -v.fov.x, v.fov.y);
        march_ndc.y = ndc_to_march(in_ndc.y, -v.fov.z, v.fov.w);
    }
    vec2 at = (march_ndc * 0.5 + 0.5) * vec2(low) - 0.5;
    ivec2 i0 = ivec2(floor(at));
    vec2 f = at - vec2(i0);

    // The four march pixels around this one: k is offset (k & 1, k >> 1).
    vec4 march[4];
    bool empty = true;
    for (int k = 0; k < 4; ++k) {
        ivec2 d = ivec2(k & 1, k >> 1);
        march[k] = texelFetch(march_image, ivec3(clamp(i0 + d, ivec2(0), low - 1), gl_ViewIndex), 0);
        empty = empty && march[k] == vec4(0.0, 0.0, 0.0, 1.0);
    }
    // Gathered at the corner the four share (the sampler clamps at the edges,
    // as above), reordered from the gather's order to k.
    vec2 corner = vec2(i0 + 1) / vec2(low);
    vec4 distances = textureGather(march_distance, vec3(corner, gl_ViewIndex), 0).wzxy;
    // No cloud as far as the four saw: the blend would leave the scene as it is. A pixel beyond
    // that may still have some, behind the edge that stopped them.
    const vec4 none = vec4(0.0, 0.0, 0.0, 1.0);
    float farthest = max(max(distances.x, distances.y), max(distances.z, distances.w));
    float depth = texelFetch(scene_depth, ivec3(pixel, gl_ViewIndex), 0).r;
    distance_here = surface_distance(depth, ray_scale(v, in_ndc));
    if (empty && (farthest >= NO_SURFACE || distance_here <= farthest ||
                  distance_fit(farthest, distance_here) > 0.5)) {
        return none;
    }

    vec4 sum = vec4(0.0);
    float weights = 0.0;
    float best = 0.0;
    for (int k = 0; k < 4; ++k) {
        ivec2 d = ivec2(k & 1, k >> 1);
        float bilinear = (d.x == 1 ? f.x : 1.0 - f.x) * (d.y == 1 ? f.y : 1.0 - f.y);
        float w = near_march_weight(bilinear, distances[k], distance_here);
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
                ivec3 at_march = ivec3(clamp(i0 + ivec2(x, y), ivec2(0), low - 1), gl_ViewIndex);
                float w = wide_march_weight(float(x) - f.x, float(y) - f.y,
                                            texelFetch(march_distance, at_march, 0).r, distance_here);
                sum += w * texelFetch(march_image, at_march, 0);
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
                cubic += wx[x] * wy[y] * texelFetch(march_image, ivec3(p, gl_ViewIndex), 0);
            }
        }
        cubic = clamp(cubic, least, most);
        // Only where all four fit: at an edge of the scene the blend above knows better.
        vec4 fits = vec4(distance_fit(distances.x, distance_here), distance_fit(distances.y, distance_here), distance_fit(distances.z, distance_here), distance_fit(distances.w, distance_here));
        m = mix(m, cubic, smoothstep(0.3, 0.9, min(min(fits.x, fits.y), min(fits.z, fits.w))));
    }
    return m;
}

void main() {
    ViewData v = frame.views[gl_ViewIndex];
    float surface;
    vec4 m = near_here(ivec2(gl_FragCoord.xy), v, surface);
#ifdef FAR
    if (m.a > 0.01) {
        vec4 behind = far_here(view_ray(v, in_ndc), surface);
        m = vec4(m.rgb + m.a * behind.rgb, m.a * behind.a);
    }
#endif
    if (m.a > 0.998) {
        discard;
    }
    // Premultiplied blend over the scene: radiance + scene * (1 - (1 - transmittance)).
    out_color = vec4(m.rgb, 1.0 - m.a);
}
