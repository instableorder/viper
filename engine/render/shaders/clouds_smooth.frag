#version 460
#extension GL_GOOGLE_include_directive : require
// The march image, each pixel mixed with those around it, far clouds more than near ones
// (clouds_upsample.h). It takes the detail out of far clouds that is as fine as the pixels, for the
// price of a little sharpness. A neighbour counts by how well its surface fits, so clouds stay on
// their side of a ridge or the cockpit's edge.
#include "clouds.glsl"
#include "clouds_upsample.h"

layout(set = 1, binding = 7) uniform sampler2DArray march_image;     // linear
layout(set = 1, binding = 8) uniform sampler2DArray march_distance;  // clouds_march.frag

layout(location = 0) in vec2 in_ndc;
layout(location = 0) out vec4 out_march;

void main() {
    ivec2 size = textureSize(march_image, 0).xy;
    vec2 pixel = 1.0 / vec2(size);
    vec2 uv = gl_FragCoord.xy * pixel;
    // The mean of a linear read at each corner of this pixel holds all nine.
    vec4 mean = vec4(0.0);
    for (int k = 0; k < 4; ++k) {
        vec3 corner = vec3(uv + (vec2(k & 1, k >> 1) - 0.5) * pixel, gl_ViewIndex);
        mean += 0.25 * textureLod(march_image, corner, 0.0);
    }
    if (mean == vec4(0.0, 0.0, 0.0, 1.0)) {
        out_march = mean;  // no cloud
        return;
    }
    ivec2 at = ivec2(gl_FragCoord.xy);
    if (pc.calm == 0.0) {
        out_march = texelFetch(march_image, ivec3(at, gl_ViewIndex), 0);
        return;
    }
    ivec2 last = size - 1;
    // How far away the cloud around here is, more of it counting more.
    float cloud = 0.0;
    float seen = 0.0;
    for (int k = 0; k < 9; ++k) {
        ivec3 p = ivec3(clamp(at + ivec2(k % 3, k / 3) - 1, ivec2(0), last), gl_ViewIndex);
        float share = 1.0 - texelFetch(march_image, p, 0).a;
        cloud += share * texelFetch(march_distance, p, 0).g;
        seen += share;
    }
    cloud /= max(seen, 1e-6);
    vec2 here = texelFetch(march_distance, ivec3(at, gl_ViewIndex), 0).rg;
    vec4 sum = vec4(0.0);
    float weights = 0.0;
    int reach = cloud > SMOOTH_FAR_FROM_M ? 2 : 1;
    for (int y = -reach; y <= reach; ++y) {
        for (int x = -reach; x <= reach; ++x) {
            ivec3 p = ivec3(clamp(at + ivec2(x, y), ivec2(0), last), gl_ViewIndex);
            vec2 there = texelFetch(march_distance, p, 0).rg;
            float w = smooth_weight(float(x), float(y), cloud) *
                      smooth_fit(there.r, there.g, here.r, here.g);
            sum += w * texelFetch(march_image, p, 0);
            weights += w;
        }
    }
    out_march = sum / weights;
}
