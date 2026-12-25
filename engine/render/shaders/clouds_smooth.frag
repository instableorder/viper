#version 460
#extension GL_GOOGLE_include_directive : require
// The march image, each pixel mixed with its eight neighbours (1 2 1 across and down). One ray a
// pixel leaves far clouds with detail as fine as the pixels, which flickers when the head turns;
// this takes it out, for the price of a little sharpness. A neighbour counts by how well the
// distance it stopped at fits, so clouds stay on their side of a ridge or the cockpit's edge.
#include "clouds.glsl"
#include "clouds_upsample.h"

layout(set = 1, binding = 7) uniform sampler2DArray march_image;     // linear
layout(set = 1, binding = 8) uniform sampler2DArray march_distance;  // distance the march stopped at

layout(location = 0) in vec2 in_ndc;
layout(location = 0) out vec4 out_march;

void main() {
    vec2 pixel = 1.0 / vec2(textureSize(march_image, 0).xy);
    vec2 uv = gl_FragCoord.xy * pixel;
    // The four corners of this pixel: a gather at each holds all nine distances, and the mean of a
    // linear read at each is the 1 2 1 mix.
    vec4 mean = vec4(0.0);
    float nearest = NO_SURFACE;
    for (int k = 0; k < 4; ++k) {
        vec3 corner = vec3(uv + (vec2(k & 1, k >> 1) - 0.5) * pixel, gl_ViewIndex);
        vec4 d = textureGather(march_distance, corner, 0);
        nearest = min(nearest, min(min(d.x, d.y), min(d.z, d.w)));
        mean += 0.25 * textureLod(march_image, corner, 0.0);
    }
    if (nearest >= NO_SURFACE || mean == vec4(0.0, 0.0, 0.0, 1.0)) {
        out_march = mean;  // no surface to mind, or no cloud
        return;
    }
    ivec2 last = textureSize(march_image, 0).xy - 1;
    ivec2 at = ivec2(gl_FragCoord.xy);
    float here = texelFetch(march_distance, ivec3(at, gl_ViewIndex), 0).r;
    vec4 sum = vec4(0.0);
    float weights = 0.0;
    for (int y = -1; y <= 1; ++y) {
        for (int x = -1; x <= 1; ++x) {
            ivec3 p = ivec3(clamp(at + ivec2(x, y), ivec2(0), last), gl_ViewIndex);
            float w = float((2 - abs(x)) * (2 - abs(y))) *
                      distance_fit(texelFetch(march_distance, p, 0).r, here);
            sum += w * texelFetch(march_image, p, 0);
            weights += w;
        }
    }
    out_march = sum / weights;
}
