// Terrain detail materials (terrain plan PR 7, DR-54): tiling textures
// drawn into the ground close up, by surface class and slope, blended by
// their heights. The imagery keeps the colour: a material contributes its
// texture divided by its own mean albedo, so it adds variation around the
// imagery's hue instead of replacing it. Included by terrain.frag.
#ifndef VIPER_TERRAIN_DETAIL_GLSL
#define VIPER_TERRAIN_DETAIL_GLSL

layout(set = 1, binding = 5) uniform usampler2DArray terrain_classes;  // texelFetch only
layout(set = 1, binding = 6) uniform sampler2DArray detail_albedo;     // rgb colour, a height
layout(set = 1, binding = 7) uniform sampler2DArray detail_normal;     // rg: x east, y north
layout(set = 1, binding = 8, std430) readonly buffer TerrainDetailBlock {
    TerrainDetail detail;
};

// Hash of an integer lattice point, 0..1.
float detail_hash(vec2 p) {
    vec3 q = fract(vec3(p.xyx) * 0.1031);
    q += dot(q, q.yzx + 33.33);
    return fract((q.x + q.y) * q.z);
}

// Value noise with a lattice that wraps every `period` cells (so it runs on
// across the ground coordinates' wrap), 0..1.
float detail_noise(vec2 p, float period) {
    vec2 i = floor(p);
    vec2 f = p - i;
    f = f * f * (3.0 - 2.0 * f);
    vec2 i1 = mod(i + 1.0, period);
    i = mod(i, period);
    float a = detail_hash(i);
    float b = detail_hash(vec2(i1.x, i.y));
    float c = detail_hash(vec2(i.x, i1.y));
    float d = detail_hash(i1);
    return mix(mix(a, b, f.x), mix(c, d, f.x), f.y);
}

int detail_material_of(uint cls) {
    if (cls >= 16u) {
        return -1;
    }
    return int(detail.classes[cls >> 2][cls & 3u]);
}

// One material at ground metres p, tiled without visible repetition: two
// copies of the texture at random offsets, switched by a noise over a few
// repeats, the seam between them following the texture's own contrast.
void detail_sample(int m, vec2 p, vec2 dpx, vec2 dpy, out vec4 albedo, out vec2 normal) {
    float rep = detail.materials[m].x;
    vec2 uv = p * rep;
    vec2 gx = dpx * rep;
    vec2 gy = dpy * rep;
    float cells = VIPER_TERRAIN_DETAIL_PERIOD * rep * 0.5;
    float k = detail_noise(uv * 0.5, cells) * 8.0;
    float i = floor(k);
    float f = k - i;
    vec2 oa = vec2(detail_hash(vec2(i, 7.0)), detail_hash(vec2(i, 13.0)));
    vec2 ob = vec2(detail_hash(vec2(i + 1.0, 7.0)), detail_hash(vec2(i + 1.0, 13.0)));
    vec4 a0 = textureGrad(detail_albedo, vec3(uv + oa, float(m)), gx, gy);
    vec4 a1 = textureGrad(detail_albedo, vec3(uv + ob, float(m)), gx, gy);
    vec2 n0 = textureGrad(detail_normal, vec3(uv + oa, float(m)), gx, gy).rg;
    vec2 n1 = textureGrad(detail_normal, vec3(uv + ob, float(m)), gx, gy).rg;
    float t = smoothstep(0.2, 0.8, f - 0.5 * (a0.a - a1.a));
    albedo = mix(a0, a1, t);
    normal = mix(n0, n1, t) * 2.0 - 1.0;
}

// Frame for the detail: ground metres east and south, height (m), and the
// ECEF directions east, north and up at the pixel.
struct DetailFrame {
    vec3 p;    // east, south, height (m; x and y wrap every VIPER_TERRAIN_DETAIL_PERIOD)
    vec3 dpx;  // screen derivatives of p
    vec3 dpy;
    vec3 east;
    vec3 north;
    vec3 up;
};

// The slope material, triplanar: projected along up (as the flat
// materials), east and north, weighted by how much the surface faces each
// way, so cliffs keep the texture's scale instead of stretching it down the
// slope. The bump comes back as an ECEF vector.
void detail_sample_triplanar(int m, DetailFrame f, vec3 n, out vec4 albedo, out vec3 bump) {
    vec3 a = abs(vec3(dot(n, f.east), dot(n, f.north), dot(n, f.up)));
    vec3 w = a * a * a * a;
    w /= max(w.x + w.y + w.z, 1e-6);
    albedo = vec4(0.0);
    bump = vec3(0.0);
    vec4 t;
    vec2 b;
    // The height wraps too (every repeat divides the period): no seam.
    float z = mod(f.p.z, VIPER_TERRAIN_DETAIL_PERIOD);
    if (w.z > 0.02) {
        detail_sample(m, f.p.xy, f.dpx.xy, f.dpy.xy, t, b);
        albedo += t * w.z;
        bump += (f.east * b.x + f.north * b.y) * w.z;
    }
    if (w.x > 0.02) {  // facing east or west: a wall along north, texture (north, up)
        detail_sample(m, vec2(-f.p.y, -z), -vec2(f.dpx.y, f.dpx.z), -vec2(f.dpy.y, f.dpy.z), t, b);
        albedo += t * w.x;
        bump += (f.north * b.x + f.up * b.y) * w.x;
    }
    if (w.y > 0.02) {  // facing north or south: a wall along east, texture (east, up)
        detail_sample(m, vec2(f.p.x, -z), vec2(f.dpx.x, -f.dpx.z), vec2(f.dpy.x, -f.dpy.z), t, b);
        albedo += t * w.y;
        bump += (f.east * b.x + f.up * b.y) * w.y;
    }
}

// Detail at a pixel of a node: `ratio` multiplies the imagery's albedo,
// `bump` (ECEF) tilts the normal n; both already faded by distance. False
// where there is nothing to add.
bool terrain_detail(int layer, TerrainSlot s, vec2 uv, DetailFrame fr, vec3 n, float dist,
                    out vec3 ratio, out vec3 bump) {
    ratio = vec3(1.0);
    bump = vec3(0.0);
    vec2 p = fr.p.xy;
    float flatness = dot(n, fr.up);
    float fade = 1.0 - smoothstep(detail.info.y, detail.info.z, dist);
    if (detail.info.x <= 0.0 || fade <= 0.0) {
        return false;
    }

    // Surface classes around the pixel, bilinear, with the lookup wobbled
    // by a few metres so class borders do not follow the class grid.
    vec2 wob = vec2(detail_noise(p * 0.2, VIPER_TERRAIN_DETAIL_PERIOD * 0.2),
                    detail_noise(p * 0.2 + 17.0, VIPER_TERRAIN_DETAIL_PERIOD * 0.2)) -
               0.5;
    vec2 t = (uv + wob * 6.0 / s.detail.zw) * float(VIPER_TERRAIN_CLASS_SIZE) - 0.5;
    ivec2 i0 = ivec2(floor(t));
    vec2 f = t - vec2(i0);
    int mats[5];
    float w[5];
    float cw[4] = float[4]((1.0 - f.x) * (1.0 - f.y), f.x * (1.0 - f.y), (1.0 - f.x) * f.y,
                           f.x * f.y);
    int count = 0;
    float steep = 1.0 - smoothstep(0.80, 0.90, flatness);  // about 37 to 26 degrees
    int slope_m = int(detail.info.w);
    if (slope_m < 0) {
        steep = 0.0;
    }
    for (int q = 0; q < 4; ++q) {
        ivec2 c = clamp(i0 + ivec2(q & 1, q >> 1), ivec2(0),
                        ivec2(VIPER_TERRAIN_CLASS_SIZE - 1));
        int m = detail_material_of(texelFetch(terrain_classes, ivec3(c, layer), 0).r);
        float wq = cw[q] * (1.0 - steep);
        bool merged = false;
        for (int e = 0; e < count; ++e) {
            if (mats[e] == m) {
                w[e] += wq;
                merged = true;
            }
        }
        if (!merged) {
            mats[count] = m;
            w[count] = wq;
            ++count;
        }
    }
    if (steep > 0.0) {
        bool merged = false;
        for (int e = 0; e < count; ++e) {
            if (mats[e] == slope_m) {
                w[e] += steep;
                merged = true;
            }
        }
        if (!merged) {
            mats[count] = slope_m;
            w[count] = steep;
            ++count;
        }
    }

    // Each material's texture, then the blend: where two meet, the one
    // whose height stands higher shows (stones through sand, not a fade).
    vec4 a[5];
    vec3 nm[5];
    float top = -1.0;
    for (int e = 0; e < count; ++e) {
        if (mats[e] < 0 || w[e] <= 0.0) {
            a[e] = vec4(1.0, 1.0, 1.0, 0.5);  // no material here: the imagery as it is
            nm[e] = vec3(0.0);
        } else if (mats[e] == slope_m) {
            detail_sample_triplanar(mats[e], fr, n, a[e], nm[e]);
            a[e].rgb /= max(detail.mean[mats[e]].rgb, vec3(0.01));
        } else {
            vec2 b2;
            detail_sample(mats[e], p, fr.dpx.xy, fr.dpy.xy, a[e], b2);
            nm[e] = fr.east * b2.x + fr.north * b2.y;
            a[e].rgb /= max(detail.mean[mats[e]].rgb, vec3(0.01));
        }
        top = max(top, a[e].a + w[e]);
    }
    float sum = 0.0;
    vec3 r = vec3(0.0);
    vec3 b = vec3(0.0);
    for (int e = 0; e < count; ++e) {
        float we = w[e] > 0.0 ? max(a[e].a + w[e] - top + 0.25, 0.0) : 0.0;
        r += a[e].rgb * we;
        b += nm[e] * we;
        sum += we;
    }
    if (sum <= 0.0) {
        return false;
    }
    ratio = mix(vec3(1.0), clamp(r / sum, vec3(0.2), vec3(3.0)), fade);
    bump = b / sum * fade;
    return true;
}

#endif

// Gloss (0 matte .. 1 mirror) of the ground at a pixel of a node, from its
// surface classes' materials, at any distance: the sun glints off asphalt,
// snow and dry lake beds far beyond where the textures fade. 0 without
// materials.
float terrain_gloss(int layer, vec2 uv, float flatness) {
    if (detail.info.x <= 0.0) {
        return 0.0;
    }
    vec2 t = uv * float(VIPER_TERRAIN_CLASS_SIZE) - 0.5;
    ivec2 i0 = ivec2(floor(t));
    vec2 f = t - vec2(i0);
    float g[4];
    for (int q = 0; q < 4; ++q) {
        ivec2 c = clamp(i0 + ivec2(q & 1, q >> 1), ivec2(0), ivec2(VIPER_TERRAIN_CLASS_SIZE - 1));
        int m = detail_material_of(texelFetch(terrain_classes, ivec3(c, layer), 0).r);
        g[q] = m < 0 ? 0.0 : detail.materials[m].z;
    }
    float gloss = mix(mix(g[0], g[1], f.x), mix(g[2], g[3], f.x), f.y);
    int slope_m = int(detail.info.w);
    if (slope_m >= 0) {
        gloss = mix(gloss, detail.materials[slope_m].z, 1.0 - smoothstep(0.80, 0.90, flatness));
    }
    return gloss;
}
