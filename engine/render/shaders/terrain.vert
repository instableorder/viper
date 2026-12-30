#version 460
#extension GL_GOOGLE_include_directive : require
// Terrain nodes, one instanced draw per mesh density. The grid is implicit:
// vertex index -> post (i, j) of the finest grid, or a skirt vertex below an
// edge post. Position = the node frame at the post plus up times the height,
// which blends to the parent's across the morph band, so both sides of an
// edge between levels follow the same heights. On the ordinary grid the odd
// posts also slide to their even neighbour (CDLOD-style), so a fully morphed
// node has the vertices and triangles of a parent on that grid.
#include "atmosphere.glsl"
#include "cloud_shade.glsl"
#include "terrain.glsl"

layout(location = 0) out vec3 out_rel;  // relative to the view's reference eye
layout(location = 1) out vec2 out_uv;
layout(location = 2) out vec3 out_tu;  // frame tangents per unit u (east), v (south)
layout(location = 3) out vec3 out_tv;
layout(location = 4) flat out int out_instance;
layout(location = 5) out float out_skirt;  // 0 on the surface, 1 at a skirt's bottom
// The air changes so little across a triangle that its corners will do.
layout(location = 6) out vec3 out_sun;          // what the air leaves of the sun
layout(location = 7) out vec4 out_haze;         // aerial_perspective
layout(location = 8) out vec3 out_cloud_place;  // cloud_shade_place
layout(location = 9) out float out_height;      // m above the ellipsoid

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
    float h = terrain_height(layer, s, uv);
    float dist = length(inst.origin.xyz + p + up * h);
    float k = terrain_morph(inst, dist);
    if (k > 0.0) {
        float slide = pc.anchor.w;
        if (slide > 0.0) {
            uv = (vec2(g) - mod(vec2(g), 2.0 * slide) * k) / float(T_GRID);
            terrain_frame(s, uv, p, up, tu, tv);
            h = terrain_height(layer, s, uv);
        }
        int parent = int(inst.morph.z);
        int q = int(inst.morph.w);
        vec2 puv = (uv + vec2(q & 1, q >> 1)) * 0.5;
        h = mix(h, terrain_height(parent, terrain_slots[parent], puv), k);
    }
    vec3 pos = p + up * h;
    if (skirt) {
        pos -= up * max(s.height.z, pc.origin.w * dist);
    }
    vec3 rel = inst.origin.xyz + pc.origin.xyz + pos;
    out_rel = rel;
    out_uv = uv;
    out_tu = tu;
    out_tv = tv;
    out_instance = gl_InstanceIndex;
    out_skirt = skirt ? 1.0 : 0.0;
    vec4 eye = frame.views[0].eye_up;  // the same for both eyes, or all of this is done twice
    vec3 from_centre = eye.xyz * (bottom_radius() + eye.w * 1e-3) + rel * 1e-3;
    float r = length(from_centre);
    out_sun = sun_transmittance(r, dot(from_centre / r, frame.sun_dir.xyz));
    out_haze = aerial_perspective(rel);
    out_cloud_place = cloud_shade_place(rel);
    out_height = h;
    gl_Position = frame.views[gl_ViewIndex].view_proj * vec4(rel, 1.0);
}
