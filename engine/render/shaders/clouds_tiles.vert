#version 460
#extension GL_GOOGLE_include_directive : require
// The picture in tiles of VIPER_CLOUDS_TILE pixels, two triangles each, for clouds_upsample.frag. A tile without cloud
// (clouds_tiles.comp) is left out: that is most of them, and to find for each of their pixels that there is nothing took
// more time than the clouds.
#include "clouds.glsl"
#include "clouds_far.glsl"
#include "clouds_upsample.h"

layout(set = 1, binding = 7) uniform sampler2DArray far_image;
layout(set = 1, binding = 9) uniform sampler2DArray march_image;
#ifdef SHARED
layout(set = 1, binding = 14) uniform sampler2DArray shared_image;
#endif
layout(set = 1, binding = 16) uniform usampler2DArray cells;

layout(location = 0) out vec2 out_ndc;
layout(location = 1) flat out uint out_layers;  // VIPER_HAS_*

// Whether there is cloud in an image of `size` pixels between two places (0..1), or so close by that the upsample looks there.
bool any_between(int image, ivec2 size, vec2 low, vec2 high) {
    // clouds_upsample.frag looks up to three pixels away, and in the far view a cloud may have moved into the next cell before
    // one of its pixels there has had its turn.
    vec2 around = 8.0 / vec2(size);
    ivec2 from = ivec2(floor((low - around) * float(VIPER_CLOUDS_CELLS)));
    ivec2 to = ivec2(floor((high + around) * float(VIPER_CLOUDS_CELLS)));
    from = clamp(from, ivec2(0), ivec2(VIPER_CLOUDS_CELLS - 1));
    to = clamp(to, ivec2(0), ivec2(VIPER_CLOUDS_CELLS - 1));
    for (int y = from.y; y <= to.y; ++y) {
        for (int x = from.x; x <= to.x; ++x) {
            if (texelFetch(cells, ivec3(x, y, image), 0).r != 0u) {
                return true;
            }
        }
    }
    return false;
}

void main() {
    ViewData v = frame.views[gl_ViewIndex];
    ivec2 tiles = (ivec2(v.viewport.xy) + VIPER_CLOUDS_TILE - 1) / VIPER_CLOUDS_TILE;
    int index = gl_VertexIndex / 6;
    ivec2 tile = ivec2(index % tiles.x, index / tiles.x);
    vec2 low = 2.0 * min(vec2(tile * VIPER_CLOUDS_TILE) * v.viewport.zw, vec2(1.0)) - 1.0;
    vec2 high = 2.0 * min(vec2((tile + 1) * VIPER_CLOUDS_TILE) * v.viewport.zw, vec2(1.0)) - 1.0;

    vec2 at_low = low;
    vec2 at_high = high;
    if (pc.layer.w > 0.0) {
        at_low = vec2(ndc_to_march(low.x, -v.fov.x, v.fov.y), ndc_to_march(low.y, -v.fov.z, v.fov.w));
        at_high = vec2(ndc_to_march(high.x, -v.fov.x, v.fov.y), ndc_to_march(high.y, -v.fov.z, v.fov.w));
    }
    out_layers = 0u;
    if (any_between(gl_ViewIndex, textureSize(march_image, 0).xy, 0.5 * at_low + 0.5, 0.5 * at_high + 0.5)) {
        out_layers |= VIPER_HAS_NEAR;
    }
    // The other images are turned against this one: what holds the corners of the tile in them.
    vec4 in_shared = vec4(1.0e9, 1.0e9, -1.0e9, -1.0e9);
    vec4 in_far = in_shared;
    for (int k = 0; k < 4; ++k) {
        vec3 dir = view_ray(v, vec2((k & 1) == 0 ? low.x : high.x, (k & 2) == 0 ? low.y : high.y));
        vec2 at = shared_place(dir);
        in_shared = vec4(min(in_shared.xy, at), max(in_shared.zw, at));
        at = far_place(dir * mat3(far.axes), far.shape.x).xy;
        in_far = vec4(min(in_far.xy, at), max(in_far.zw, at));
    }
#ifdef SHARED
    if (any_between(VIPER_CELLS_SHARED, textureSize(shared_image, 0).xy, in_shared.xy, in_shared.zw)) {
        out_layers |= VIPER_HAS_SHARED;
    }
#endif
    if (any_between(VIPER_CELLS_FAR, textureSize(far_image, 0).xy, in_far.xy, in_far.zw)) {
        out_layers |= VIPER_HAS_FAR;
    }

    int corner = gl_VertexIndex % 6;
    bool right = corner == 1 || corner == 4 || corner == 5;
    bool lower = corner == 2 || corner == 3 || corner == 5;
    out_ndc = vec2(right ? high.x : low.x, lower ? high.y : low.y);
    // Veils under the eye are not in any of them.
    bool shown = out_layers != 0u || far.reach.w > 0.0;
    gl_Position = shown ? vec4(out_ndc, 0.0, 1.0) : vec4(2.0, 2.0, 0.0, 1.0);
}
