// Terrain nodes (TerrainRenderer, terrain plan PR 3): the set 1 resources
// and the functions the vertex and fragment shaders share.
#ifndef VIPER_TERRAIN_GLSL
#define VIPER_TERRAIN_GLSL

#include "common.glsl"

layout(set = 1, binding = 0) uniform sampler2DArray terrain_albedo;
layout(set = 1, binding = 1) uniform sampler2DArray terrain_heights;  // textureGather only: unfiltered
layout(set = 1, binding = 2, std430) readonly buffer TerrainSlots {
    TerrainSlot terrain_slots[];
};
layout(set = 1, binding = 3, std430) readonly buffer TerrainInstances {
    TerrainInstance terrain_instances[];
};
layout(set = 1, binding = 4) uniform sampler2DArray terrain_horizon;  // shadow cache

layout(push_constant) uniform PushBlock {
    TerrainPush pc;
};

const int T_GRID = VIPER_TERRAIN_MESH_GRID;
const int T_POSTS = VIPER_TERRAIN_MESH_GRID + 1;
const float T_SAMPLES = float(VIPER_TERRAIN_HEIGHT_SIZE - 3);  // sample intervals per node side

// Morph factor at a distance from the terrain origin: 0 on the node's own
// grid, 1 on its parent's.
float terrain_morph(TerrainInstance inst, float dist) {
    return clamp((dist - inst.morph.x) * inst.morph.y, 0.0, 1.0);
}

// The 2x2 height texels from integer sample coordinates t (0..258, border
// included; both t and t + 1 inside), in metres above the ellipsoid, in
// textureGather's order: x is t + (0, 1), y t + (1, 1), z t + (1, 0), w t.
// The gather aims at the corner the four texels share.
vec4 terrain_texels(int layer, TerrainSlot s, ivec2 t) {
    vec2 corner = vec2(t + 1) / float(VIPER_TERRAIN_HEIGHT_SIZE);
    return s.height.x + s.height.y * textureGather(terrain_heights, vec3(corner, layer), 0);
}

// Height at node coordinates uv (0..1), bilinear between samples with full
// float weights.
float terrain_height(int layer, TerrainSlot s, vec2 uv) {
    vec2 p = uv * T_SAMPLES + 1.0;  // texel coordinates of the sample grid
    ivec2 i = clamp(ivec2(floor(p)), ivec2(1), ivec2(int(T_SAMPLES)));
    vec2 f = clamp(p - vec2(i), 0.0, 1.0);
    vec4 h = terrain_texels(layer, s, i);
    return mix(mix(h.w, h.z, f.x), mix(h.x, h.y, f.x), f.y);
}

// Height gradient per unit of u and v (metres): central differences at the
// four samples around uv, blended bilinearly, so the slope is continuous
// across samples and across node edges (the border samples).
vec2 terrain_gradient(int layer, TerrainSlot s, vec2 uv) {
    vec2 p = uv * T_SAMPLES + 1.0;
    ivec2 i = clamp(ivec2(floor(p)), ivec2(1), ivec2(int(T_SAMPLES)));
    vec2 f = clamp(p - vec2(i), 0.0, 1.0);
    float h[4][4];
    for (int y = 0; y < 4; y += 2) {
        for (int x = 0; x < 4; x += 2) {
            vec4 t = terrain_texels(layer, s, i + ivec2(x - 1, y - 1));
            h[y][x] = t.w;
            h[y][x + 1] = t.z;
            h[y + 1][x] = t.x;
            h[y + 1][x + 1] = t.y;
        }
    }
    vec2 g[2][2];
    for (int y = 0; y < 2; ++y) {
        for (int x = 0; x < 2; ++x) {
            g[y][x] = vec2(h[y + 1][x + 2] - h[y + 1][x], h[y + 2][x + 1] - h[y][x + 1]) * 0.5;
        }
    }
    vec2 d = mix(mix(g[0][0], g[0][1], f.x), mix(g[1][0], g[1][1], f.x), f.y);
    return d * T_SAMPLES;
}

// The node frame at uv: point on the ellipsoid relative to the node origin,
// geodetic up, and the tangents per unit of u (east) and v (south).
void terrain_frame(TerrainSlot s, vec2 uv, out vec3 p, out vec3 up, out vec3 tu, out vec3 tv) {
    vec3 wu = vec3(2.0 * (uv.x - 0.5) * (uv.x - 1.0), -4.0 * uv.x * (uv.x - 1.0),
                   2.0 * uv.x * (uv.x - 0.5));
    vec3 wv = vec3(2.0 * (uv.y - 0.5) * (uv.y - 1.0), -4.0 * uv.y * (uv.y - 1.0),
                   2.0 * uv.y * (uv.y - 0.5));
    vec3 du = vec3(4.0 * uv.x - 3.0, 4.0 - 8.0 * uv.x, 4.0 * uv.x - 1.0);
    vec3 dv = vec3(4.0 * uv.y - 3.0, 4.0 - 8.0 * uv.y, 4.0 * uv.y - 1.0);
    p = vec3(0.0);
    up = vec3(0.0);
    tu = vec3(0.0);
    tv = vec3(0.0);
    for (int j = 0; j < 3; ++j) {
        for (int i = 0; i < 3; ++i) {
            vec3 c = s.frame[3 * j + i].xyz;
            p += wu[i] * wv[j] * c;
            up += wu[i] * wv[j] * s.up[3 * j + i].xyz;
            tu += du[i] * wv[j] * c;
            tv += wu[i] * dv[j] * c;
        }
    }
    up = normalize(up);
}

#endif
