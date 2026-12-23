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
    ViewData v = frame.views[gl_ViewIndex];
    ivec2 pixel = ivec2(gl_FragCoord.xy);
    float depth = texelFetch(scene_depth, ivec3(pixel, gl_ViewIndex), 0).r;
    float distance_here = surface_distance(depth, ray_scale(v, in_ndc));

    ivec2 full = textureSize(scene_depth, 0).xy;
    ivec2 low = textureSize(march_image, 0).xy;
    vec2 at = (vec2(pixel) + 0.5) * vec2(low) / vec2(full) - 0.5;
    ivec2 i0 = ivec2(floor(at));
    vec2 f = at - vec2(i0);

    vec4 sum = vec4(0.0);
    float weights = 0.0;
    for (int k = 0; k < 4; ++k) {
        ivec2 d = ivec2(k & 1, k >> 1);
        ivec3 p = ivec3(clamp(i0 + d, ivec2(0), low - 1), gl_ViewIndex);
        float bilinear = (d.x == 1 ? f.x : 1.0 - f.x) * (d.y == 1 ? f.y : 1.0 - f.y);
        float apart = abs(texelFetch(march_distance, p, 0).r - distance_here);
        float w = bilinear * (1e-3 + exp(-apart / (0.1 * distance_here + 5.0)));
        sum += w * texelFetch(march_image, p, 0);
        weights += w;
    }
    vec4 m = sum / max(weights, 1e-9);
    // Premultiplied blend over the scene: radiance + scene * (1 - (1 - transmittance)).
    out_color = vec4(m.rgb, 1.0 - m.a);
}
