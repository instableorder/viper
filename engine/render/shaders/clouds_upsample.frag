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
#include "clouds.glsl"
#include "clouds_upsample.h"

layout(set = 1, binding = 6) uniform sampler2DArray scene_depth;     // resolved, full size
layout(set = 1, binding = 8) uniform sampler2DArray march_distance;  // distance the march stopped at
layout(set = 1, binding = 9) uniform sampler2DArray march_image;     // radiance rgb, transmittance

layout(location = 0) in vec2 in_ndc;
layout(location = 0) out vec4 out_color;

void main() {
    ivec2 pixel = ivec2(gl_FragCoord.xy);
    ivec2 full = textureSize(scene_depth, 0).xy;
    ivec2 low = textureSize(march_image, 0).xy;
    ViewData v = frame.views[gl_ViewIndex];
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
    float farthest = max(max(distances.x, distances.y), max(distances.z, distances.w));
    if (empty && farthest >= NO_SURFACE) {
        discard;
    }
    float depth = texelFetch(scene_depth, ivec3(pixel, gl_ViewIndex), 0).r;
    float distance_here = surface_distance(depth, ray_scale(v, in_ndc));
    if (empty && (distance_here <= farthest || distance_fit(farthest, distance_here) > 0.5)) {
        discard;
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
            discard;  // nearer than all of them: their cloud may lie behind this pixel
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
    // Premultiplied blend over the scene: radiance + scene * (1 - (1 - transmittance)).
    out_color = vec4(m.rgb, 1.0 - m.a);
}
