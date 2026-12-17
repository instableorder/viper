#version 460
#extension GL_GOOGLE_include_directive : require
// Terrain nodes, all in one instanced draw. The grid is implicit: vertex
// index -> post (i, j) of the 65 x 65 grid, or a skirt vertex below an edge
// post. Position = the node frame at the post plus up times the height,
// after sliding onto the parent's grid across the morph band (CDLOD-style:
// odd posts move to their even neighbour, so a fully morphed node has the
// parent's vertices and triangles).
#include "terrain.glsl"

layout(location = 0) out vec3 out_rel;  // relative to the view's reference eye
layout(location = 1) out vec2 out_uv;
layout(location = 2) out vec3 out_tu;  // frame tangents per unit u (east), v (south)
layout(location = 3) out vec3 out_tv;
layout(location = 4) flat out int out_instance;
layout(location = 5) out float out_skirt;  // 0 on the surface, 1 at a skirt's bottom

void main() {
    TerrainInstance inst = terrain_instances[gl_InstanceIndex];
    int layer = int(inst.origin.w);
    TerrainSlot s = terrain_slots[layer];
    int vi = gl_VertexIndex;
    ivec2 g;
    bool skirt = vi >= T_POSTS * T_POSTS;
    if (!skirt) {
        g = ivec2(vi % T_POSTS, vi / T_POSTS);
    } else {
        int e = (vi - T_POSTS * T_POSTS) / T_POSTS;  // north, south, west, east
        int t = (vi - T_POSTS * T_POSTS) % T_POSTS;
        g = e < 2 ? ivec2(t, e == 0 ? 0 : T_GRID) : ivec2(e == 2 ? 0 : T_GRID, t);
    }

    // Morph factor from this post's own position (the same for the post in
    // every node that shares it).
    vec3 p, up, tu, tv;
    vec2 uv = vec2(g) / float(T_GRID);
    terrain_frame(s, uv, p, up, tu, tv);
    vec3 own = inst.origin.xyz + p + up * terrain_height(layer, s, uv);
    float k = terrain_morph(inst, length(own));
    vec2 gm = vec2(g) - fract(vec2(g) * 0.5) * 2.0 * k;
    uv = gm / float(T_GRID);

    terrain_frame(s, uv, p, up, tu, tv);
    vec3 pos = p + up * terrain_height(layer, s, uv);
    if (skirt) {
        pos -= up * s.height.z;
    }
    vec3 rel = inst.origin.xyz + pc.origin.xyz + pos;
    out_rel = rel;
    out_uv = uv;
    out_tu = tu;
    out_tv = tv;
    out_instance = gl_InstanceIndex;
    out_skirt = skirt ? 1.0 : 0.0;
    gl_Position = frame.views[gl_ViewIndex].view_proj * vec4(rel, 1.0);
}
