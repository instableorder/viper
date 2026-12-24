#version 460
#extension GL_GOOGLE_include_directive : require
// The cloud upsample (src/clouds_pass.hpp): the march image to the scene
// target's size, depth-aware. Each pixel takes the four nearest march pixels
// weighted bilinearly and by how well the distance the march stopped at agrees
// with this pixel's own depth, so clouds do not leak across the edge of the
// cockpit, an aircraft or a ridge. Then composited into the scene colour:
// scene * transmittance + radiance, with the target's alpha (the HUD mask)
// untouched (colour write mask, set by the pipeline).
//
// It reads the march image through its two textures and nothing else of the
// march, so a temporal stage can take over the march image here.
#include "clouds.glsl"

layout(set = 1, binding = 0) uniform sampler2DArray scene_depth;     // resolved, full size
layout(set = 1, binding = 2) uniform sampler2DArray march_image;     // radiance rgb, transmittance
layout(set = 1, binding = 3) uniform sampler2DArray march_distance;  // distance the march stopped at

layout(location = 0) in vec2 in_ndc;
layout(location = 0) out vec4 out_color;

void main() {
    ivec2 pixel = ivec2(gl_FragCoord.xy);
    ivec2 full = textureSize(scene_depth, 0).xy;
    ivec2 low = textureSize(march_image, 0).xy;
    vec2 at = (vec2(pixel) + 0.5) * vec2(low) / vec2(full) - 0.5;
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
    if (empty) {
        discard;  // no cloud in reach: the blend would leave the scene as it is
    }

    ViewData v = frame.views[gl_ViewIndex];
    float depth = texelFetch(scene_depth, ivec3(pixel, gl_ViewIndex), 0).r;
    float distance_here = surface_distance(depth, ray_scale(v, in_ndc));
    // Gathered at the corner the four share (the sampler clamps at the edges,
    // as above), reordered from the gather's order to k.
    vec2 corner = vec2(i0 + 1) / vec2(low);
    vec4 distances = textureGather(march_distance, vec3(corner, gl_ViewIndex), 0).wzxy;

    vec4 sum = vec4(0.0);
    float weights = 0.0;
    float best = 0.0;  // largest weight: no neighbour agrees on distance when all are at the floor
    for (int k = 0; k < 4; ++k) {
        ivec2 d = ivec2(k & 1, k >> 1);
        float bilinear = (d.x == 1 ? f.x : 1.0 - f.x) * (d.y == 1 ? f.y : 1.0 - f.y);
        float apart = abs(distances[k] - distance_here);
        float w = bilinear * (1e-3 + exp(-apart / (0.1 * distance_here + 5.0)));
        sum += w * march[k];
        weights += w;
        best = max(best, w);
    }
    // Every neighbour disagrees on distance (all weights are just the 1e-3
    // floor): a march pixel that stopped at a ridge inside its footprint.
    // Normalising the floor would smear that pixel's cloud over sky (and
    // vice versa), tearing the cloud field along the ridge as the head
    // moves. The nearest neighbour always carries bilinear >= 0.25 when
    // it agrees, so 0.01 separates the two cases.
    if (best < 0.01) {
        discard;
    }
    vec4 m = sum / max(weights, 1e-9);
    // Premultiplied blend over the scene: radiance + scene * (1 - (1 - transmittance)).
    out_color = vec4(m.rgb, 1.0 - m.a);
}
