// The layered clouds: stratus to cirrus, each a shell at its own height, below or above the cumulus
// (clouds_ray.h). They are wide and thin, so a few looks across the shell do; what they look like
// comes from the detail noise, stretched and cut differently for each kind. Shared by
// clouds_march.frag and the unit tests.
#ifndef VIPER_CLOUDS_SHEETS_H
#define VIPER_CLOUDS_SHEETS_H

#include "clouds_ray.h"

#ifdef __cplusplus
namespace viper::render::gpu {
using std::acos;
using std::sin;
#endif

// From the lowest up (clouds::Sheet has the same order). The cumulus is between the second and the
// third.
VIPER_CONST int SHEET_STRATUS = 0;
VIPER_CONST int SHEET_STRATOCUMULUS = 1;
VIPER_CONST int SHEET_ALTOCUMULUS = 2;
VIPER_CONST int SHEET_ALTOSTRATUS = 3;
VIPER_CONST int SHEET_CIRROCUMULUS = 4;
VIPER_CONST int SHEET_CIRROSTRATUS = 5;
VIPER_CONST int SHEET_CIRRUS = 6;
VIPER_CONST int SHEETS_BELOW_CUMULUS = 2;
// All layers with the cumulus as one of them: its place in the row, and how many there are.
VIPER_CONST int LAYER_CUMULUS = SHEETS_BELOW_CUMULUS;
VIPER_CONST int LAYERS = VIPER_CLOUDS_SHEETS + 1;

// Base above the ellipsoid and thickness (m).
VIPER_CONST float SHEET_BASE_M[VIPER_CLOUDS_SHEETS] = {1130.0f, 1500.0f, 5490.0f, 6070.0f,
                                                       8050.0f, 8810.0f, 9720.0f};
VIPER_CONST float SHEET_THICK_M[VIPER_CLOUDS_SHEETS] = {330.0f, 400.0f, 320.0f, 800.0f,
                                                        160.0f, 500.0f, 700.0f};
// Optical depth straight through where it is densest.
VIPER_CONST float SHEET_DEPTH[VIPER_CLOUDS_SHEETS] = {16.0f, 22.0f, 11.0f, 9.0f,
                                                      0.8f,  0.40f, 0.55f};
VIPER_CONST int SHEET_LOOKS[VIPER_CLOUDS_SHEETS] = {8, 14, 12, 5, 1, 1, 1};
// How far away it is drawn (m): high ones stand above the horizon for longer.
VIPER_CONST float SHEET_RANGE_M[VIPER_CLOUDS_SHEETS] = {220000.0f, 220000.0f, 230000.0f, 230000.0f,
                                                        240000.0f, 250000.0f, 260000.0f};

// Noise that repeats `times` over the map and is `along` times as long along the wind as across it.
// It joins up at the map's ends: 0.2 `times` and 0.2 `times` `along` are whole numbers.
VIPER_INLINE vec3 sheet_place(vec3 at, float times, float along, float slice) {
    float per_m = times / VIPER_CLOUDS_MAP_M;
    vec3 q = {(0.8f * at.x + 0.6f * at.y) * per_m, (0.8f * at.y - 0.6f * at.x) * per_m * along,
              slice};
    return q;
}

// The same turned 16 degrees further.
VIPER_INLINE vec3 sheet_place_aslant(vec3 at, float times, float along, float slice) {
    float per_m = times / VIPER_CLOUDS_MAP_M;
    vec3 q = {(0.6f * at.x + 0.8f * at.y) * per_m, (0.6f * at.y - 0.8f * at.x) * per_m * along,
              slice};
    return q;
}

VIPER_INLINE float sheet_lod(float footprint, float times) {
    return cloud_lod(footprint, VIPER_CLOUDS_MAP_M / times);
}

// Share of a noise that is left at a mip level: the coarsest still holds lumps, not the mean.
VIPER_INLINE float sheet_fade(float lod) {
    return 1.0f - smoothstep(3.5f, 5.0f, lod);
}

// The high ones are so thin that one look in the middle of the way through them shows all; several
// would beat against their fine threads and grains.
VIPER_INLINE bool sheet_is_flat(int kind) {
    return kind >= SHEET_CIRROCUMULUS;
}

// How far the wind has carried what is at a place, level (m): long bends without a kink, that
// repeat with the map.
VIPER_INLINE vec2 sheet_bend(vec3 at) {
    float x = at.x * (6.2831853f / VIPER_CLOUDS_MAP_M);
    float y = at.y * (6.2831853f / VIPER_CLOUDS_MAP_M);
    vec2 bend = {
        2100.0f * sin(2.0f * x + 3.0f * y + 0.6f) + 420.0f * sin(7.0f * y - 4.0f * x + 2.1f) +
            90.0f * sin(15.0f * x + 11.0f * y + 4.0f),
        2100.0f * sin(3.0f * x - 2.0f * y + 1.9f) + 420.0f * sin(6.0f * x + 5.0f * y + 5.2f) +
            90.0f * sin(17.0f * y - 9.0f * x + 0.3f)};
    return bend;
}

VIPER_INLINE bool sheet_is_ice(int kind) {
    return kind == SHEET_CIRROSTRATUS || kind == SHEET_CIRRUS;
}

// How much of a sheet there is in this part of the sky, about -0.6..0.6: patches of 4 to 40 km. Two
// grids turned against each other, so that nothing seems to come twice.
VIPER_INLINE float sheet_patches(int kind, vec3 at, float footprint) {
    float slice = 0.13f * float(kind) + 0.07f;
    vec3 wide_at = {at.x / VIPER_CLOUDS_MAP_M, at.y / VIPER_CLOUDS_MAP_M, slice};
    vec2 wide = cloud_detail(wide_at, sheet_lod(footprint, 1.0f));
    vec2 near = cloud_detail(sheet_place(at, 5.0f, 1.0f, slice + 0.5f),
                             max(sheet_lod(footprint, 5.0f), 1.0f));
    return 1.5f * (wide.x - CLOUD_DETAIL_MEAN.x) + 0.9f * (wide.y - CLOUD_DETAIL_MEAN.y) +
           0.5f * (near.x - CLOUD_DETAIL_MEAN.x) + 0.5f * (near.y - CLOUD_DETAIL_MEAN.y);
}

// Fleece and rolls: heads side by side in rows, blue between them unless there is much.
struct SheetPuff {
    float top;    // how far up through the sheet the cloud reaches here, 0..1 and beyond
    float rough;  // small unevenness
    float per_m;  // heads repeat this often
};

VIPER_INLINE SheetPuff sheet_puff(int kind, vec3 at, float patches, float amount, float footprint,
                                  float apart) {
    float times = kind == SHEET_STRATOCUMULUS ? 10.0f : 25.0f;
    float along = kind == SHEET_STRATOCUMULUS ? 1.5f : 1.4f;
    float per_m = times * along / VIPER_CLOUDS_MAP_M;
    vec2 bend =
        cloud_detail(sheet_place(at, times, 1.0f, 0.83f), max(sheet_lod(footprint, times), 2.5f));
    vec3 moved = at;
    moved.x += 0.25f / per_m * (bend.x - CLOUD_DETAIL_MEAN.x);
    moved.y += 0.25f / per_m * (bend.y - CLOUD_DETAIL_MEAN.y);
    float lod = sheet_lod(footprint, times * along);
    float head = sheet_fade(lod) *
                 (cloud_heads(sheet_place(moved, times, along, 0.31f), lod) - CLOUD_HEADS_MEAN);
    float small = 0.0f;
    float frizz = 0.0f;
    lod = sheet_lod(footprint, 3.0f * times * along);
    if (sheet_fade(lod) > 0.0f) {
        small =
            sheet_fade(lod) *
            (cloud_heads(sheet_place(moved, 3.0f * times, along, 0.57f), lod) - CLOUD_HEADS_MEAN);
    }
    lod = cloud_lod(max(footprint, 0.5f * apart), CLOUD_FINE_M);
    if (sheet_fade(lod) > 0.0f) {
        frizz = sheet_fade(lod) *
                (cloud_detail(at * (1.0f / CLOUD_FINE_M), lod).x - CLOUD_DETAIL_MEAN.x);
    }
    float tall = 0.8f * head + 0.35f * small + (kind == SHEET_ALTOCUMULUS ? 0.8f : 1.1f) * patches +
                 1.0f * amount - 0.42f + 0.4f * frizz;
    if (kind == SHEET_STRATOCUMULUS) {
        tall += 0.32f * smoothstep(0.7f, 1.0f, amount);  // all of it is an overcast without a hole
    }
    SheetPuff puff = {0.2f + 1.67f * tall, frizz + 0.5f * small, per_m};
    return puff;
}

// Density at a point (x) and of the thickest part of the column it is in (y), 0..1, `up` (0..1) of
// the way through the sheet. `patches`: sheet_patches there. `amount`: 0 none, 1 all it can be.
// `footprint` (m): what the look stands for. `apart` (m): how far it is from the next, level:
// nothing may be sharper than that, or the looks show as steps.
VIPER_INLINE vec2 sheet_density(int kind, vec3 at, float up, float patches, float amount,
                                float footprint, float apart) {
    if (kind == SHEET_STRATUS || kind == SHEET_ALTOSTRATUS) {
        // A grey blanket, a little uneven below and frayed where it ends. Only the soft part of the
        // noise: there are no lines in it.
        float low = kind == SHEET_STRATUS ? 1.0f : 0.0f;
        float times = mix(10.0f, 40.0f, low);
        float folds = cloud_detail(sheet_place(at, times, mix(1.5f, 4.0f, low), 0.4f + 0.10f * up),
                                   max(sheet_lod(footprint, times), 2.2f))
                          .x -
                      CLOUD_DETAIL_MEAN.x;
        float rags = cloud_detail(at * (2.0f / CLOUD_COARSE_M),
                                  max(cloud_lod(footprint, 0.5f * CLOUD_COARSE_M), 1.0f))
                         .x -
                     CLOUD_DETAIL_MEAN.x;
        float ragged = mix(0.0f, 0.35f, low) * rags;
        float cover =
            smoothstep(mix(-0.30f, -0.12f, low), mix(0.45f, 0.22f, low),
                       patches + mix(0.0f, 0.5f, low) * folds + ragged + 1.3f * amount - 0.55f);
        float uneven = mix(0.5f, 0.7f, low) * folds + mix(0.0f, 0.45f, low) * rags;
        // Nothing at its two faces: from below one enters it slowly.
        float rim =
            smoothstep(0.0f, mix(0.5f, 0.35f, low), up * clamp(1.0f + 2.5f * uneven, 0.3f, 2.0f)) *
            smoothstep(0.0f, 0.3f, (1.0f - up) * clamp(1.0f + 2.0f * uneven, 0.3f, 2.0f));
        float column = cover * clamp(0.65f + 1.5f * uneven, 0.2f, 1.0f);
        vec2 blanket = {column * rim, column};
        return blanket;
    }

    if (kind == SHEET_CIRRUS || kind == SHEET_CIRROSTRATUS) {
        // Ice falls slowly through winds that differ with height: long threads, bent where the wind
        // turns. The place is moved before the threads are read, so that they curve, and by the
        // soft part of the noise only, or they would tremble.
        vec2 bend = sheet_bend(at);
        vec3 moved = at;
        moved.x += bend.x;
        moved.y += bend.y;
        float broad = cloud_detail(sheet_place(moved, 5.0f, 5.0f, 0.27f),
                                   max(sheet_lod(footprint, 25.0f), 1.0f))
                          .x -
                      CLOUD_DETAIL_MEAN.x;
        float coarse =
            cloud_detail(sheet_place(moved, 5.0f, 14.0f, 0.47f), sheet_lod(footprint, 70.0f)).x -
            CLOUD_DETAIL_MEAN.x;
        // The ice falls out of the tufts aslant: threads like the vane of a feather.
        float fine_lod = sheet_lod(footprint, 210.0f);
        float fine = sheet_fade(fine_lod) *
                     (cloud_detail(sheet_place_aslant(moved, 15.0f, 14.0f, 0.71f), fine_lod).x -
                      CLOUD_DETAIL_MEAN.x);
        float ice;
        if (kind == SHEET_CIRROSTRATUS) {
            float veil = smoothstep(-0.30f, 0.30f, patches + 1.4f * amount - 0.50f);
            ice = veil * clamp(0.75f + 0.6f * broad + 0.5f * coarse + 0.25f * fine, 0.0f, 1.0f);
        } else {
            // Dense at one side, from where they thin away down the wind.
            vec3 upwind = moved;
            upwind.x -= 1500.0f;
            upwind.y -= 2000.0f;
            float head = cloud_detail(sheet_place(upwind, 5.0f, 5.0f, 0.27f),
                                      max(sheet_lod(footprint, 25.0f), 1.0f))
                             .x -
                         CLOUD_DETAIL_MEAN.x;
            float tufts = 1.1f * patches + 1.2f * broad + 0.6f * coarse + 0.8f * amount - 0.50f +
                          0.8f * (head - broad);
            // Combed clearly in some places, a smooth veil in others.
            float combed = smoothstep(-0.15f, 0.25f, patches + coarse);
            float vane = clamp(0.55f + mix(0.4f, 1.5f, combed) * fine + 0.7f * coarse, 0.0f, 1.0f);
            ice = smoothstep(-0.10f, 1.0f, tufts) * mix(0.2f, 1.1f, vane) +
                  0.3f * smoothstep(0.35f, 1.1f, tufts);
            ice = clamp(ice, 0.0f, 1.0f);
        }
        vec2 threads = {ice, ice};
        return threads;
    }

    if (kind == SHEET_CIRROCUMULUS) {
        // Grains in a thin veil, that never hide the blue. Two sets, or one would see them repeat.
        vec2 bend = sheet_bend(at);
        vec3 moved = at;
        moved.x += 0.2f * bend.x;
        moved.y += 0.2f * bend.y;
        float lod = sheet_lod(footprint, 70.0f);
        float grain = sheet_fade(lod) *
                      (cloud_heads(sheet_place(moved, 50.0f, 1.4f, 0.31f), lod) - CLOUD_HEADS_MEAN);
        lod = sheet_lod(footprint, 135.0f);
        grain +=
            sheet_fade(lod) *
            (cloud_heads(sheet_place_aslant(moved, 90.0f, 1.5f, 0.57f), lod) - CLOUD_HEADS_MEAN);
        float veil = smoothstep(-0.25f, 0.55f, patches + 1.3f * amount - 0.55f);
        float thin = clamp(veil * (0.35f + 0.9f * grain) + 0.3f * veil * veil, 0.0f, 1.0f);
        vec2 grains = {thin, thin};
        return grains;
    }

    SheetPuff puff = sheet_puff(kind, at, patches, amount, footprint, apart);
    float soft = (kind == SHEET_ALTOCUMULUS ? 0.36f : 0.26f) + min(8.0f * apart * puff.per_m, 0.8f);
    float base_soft =
        smoothstep(-0.05f, 0.25f, up + 0.4f * puff.rough) * smoothstep(0.0f, 0.06f, up);
    vec2 both = {smoothstep(0.0f, soft, 0.9f * (puff.top - up)) * base_soft *
                     smoothstep(0.0f, 0.12f, 1.0f - up),
                 clamp(0.25f + 0.6f * (puff.top - 0.2f) + 0.6f * puff.rough, 0.0f, 1.0f)};
    return both;
}

struct SheetLight {
    vec3 sun;       // sunlight on a surface facing the sun, in the sheet's height
    vec3 from_sky;  // as CloudLight
    vec3 from_ground;
    vec3 to_sun;       // unit vector in the field
    float sun_height;  // its z, the sine of the sun's height
    float towards;     // cosine of the angle between the ray and the sun
};

// The ring of 22 degrees that ice crystals make around the sun, red inside; per steradian.
VIPER_INLINE vec3 sheet_halo(float towards) {
    float away = acos(clamp(towards, -1.0f, 1.0f)) * 57.29578f;
    vec3 ring = {0.0f, 0.0f, 0.0f};
    vec3 at = {away - 21.7f, away - 22.1f, away - 22.6f};
    ring.x = exp(-at.x * at.x * (at.x < 0.0f ? 5.0f : 0.25f));
    ring.y = exp(-at.y * at.y * (at.y < 0.0f ? 5.0f : 0.25f));
    ring.z = exp(-at.z * at.z * (at.z < 0.0f ? 5.0f : 0.25f));
    return ring;
}

// What a sheet as deep as `depth` lets through of the light on it, scattered about.
VIPER_INLINE float sheet_diffuse(float depth) {
    return 1.0f / (1.0f + 0.11f * depth);
}

// What is left under one more sheet, on the whole, not at a place: x sunlight straight on, y
// scattered about, both over that on a level surface above all sheets.
VIPER_INLINE vec2 sheet_shade(vec2 left, int kind, float amount, float sun_height) {
    float cover = smoothstep(0.1f, 0.9f, amount);
    float depth = 0.6f * SHEET_DEPTH[kind];
    float straight = mix(1.0f, exp(-0.35f * depth / max(sun_height, 0.1f)), cover);
    float all = mix(1.0f, sheet_diffuse(depth), cover);
    vec2 under = {left.x * straight, left.x * max(all - straight, 0.0f) + left.y * all};
    return under;
}

// Light scattered towards the eye at a point with `above` of the sheet's `depth` over it. `crest`:
// 1 on its bulges .. 0 in its hollows, which light leaves last.
VIPER_INLINE vec3 sheet_lit(int kind, float above, float depth, float crest, SheetLight light) {
    // Sheets of ice are mostly holes: a low sun shines in from the side.
    float slant = max(light.sun_height, sheet_is_ice(kind) ? 0.25f : 0.06f);
    float once = 0.75f * henyey_greenstein(0.82f, light.towards) +
                 0.25f * henyey_greenstein(-0.1f, light.towards);
    // Most of what is scattered goes almost straight on: the sun is a bright patch through a deck.
    float ahead = 0.5f * henyey_greenstein(0.93f, light.towards) * exp(-0.3f * above / slant);
    vec3 direct = light.sun * (once * exp(-above / slant) + ahead);
    if (sheet_is_ice(kind)) {
        float share = kind == SHEET_CIRROSTRATUS ? 0.10f : 0.03f;
        vec3 halo = sheet_halo(light.towards);
        direct.x += share * light.sun.x * halo.x;
        direct.y += share * light.sun.y * halo.y;
        direct.z += share * light.sun.z * halo.z;
    }
    // Many times. What the deck does not let through leaves by the top; the flux is the same at
    // every depth, so the light falls evenly from there to the base. Without what was scattered
    // once.
    float share_down = above / max(depth, 1e-3f);
    float many = (1.0f - exp(-0.7f * depth / slant)) *
                 (mix(0.3f, 0.8f, share_down) + 0.11f * max(depth - above, 0.0f)) *
                 sheet_diffuse(depth);
    vec3 spread = light.sun * (slant * many * mix(0.45f, 1.0f, crest) * 0.3183099f);
    // The shares of sky and ground are those of the cumulus (cloud_lit).
    vec3 around = light.from_sky * (1.8f * sheet_diffuse(above) * mix(0.75f, 1.0f, crest)) +
                  light.from_ground * (0.5f * sheet_diffuse(depth - above));
    return direct + spread + around * 0.2069f;
}

struct SheetMarch {
    vec3 light;
    float transmittance;
    float distance;  // of its middle, by what is seen (m)
    float farthest;  // where the last of it shows (m)
};

// From `start` to `end` metres along the ray, both inside the sheet's shell.
VIPER_INLINE SheetMarch march_sheet(int kind, CloudRay ray, SheetLight light, float amount,
                                    float start, float end) {
    vec3 dark = {0.0f, 0.0f, 0.0f};
    SheetMarch seen = {dark, 1.0f, start, start};
    float thick = SHEET_THICK_M[kind];
    float sigma = SHEET_DEPTH[kind] / thick;
    int looks = SHEET_LOOKS[kind];
    bool is_flat = sheet_is_flat(kind);
    bool puffs = kind == SHEET_STRATOCUMULUS || kind == SHEET_ALTOCUMULUS;
    float way = end - start;
    float begins = smoothstep(0.0f, 0.08f, amount);  // a little of it is thin, not a few patches
    // A flat ray stays in the shell for many times its thickness: near looks are closer together.
    float power = 1.0f + min(way / (15.0f * thick), 1.5f);
    float level = sqrt(max(1.0f - ray.climb * ray.climb, 0.0f));
    // Towards the sun, to where a third of the sheet is behind.
    float to_sun = 0.33f * thick / max(light.sun_height, 0.35f);
    float gone = 0.0f;
    float opacity = 0.0f;
    float middle = 0.0f;
    float last = 0.0f;
    vec3 last_light = dark;
    // From look to look, each as dense as the mean of the two: no steps between them.
    for (int i = 0; i <= looks; ++i) {
        float next = way * pow(float(i) / float(looks), power);
        float part = next - gone;
        float ahead = way * pow(min(float(i) + 1.0f, float(looks)) / float(looks), power) - next;
        float t = start + next;
        gone = next;
        vec3 at = cloud_ray_at(ray, is_flat ? start + 0.5f * way : t);
        float up = clamp((at.z - SHEET_BASE_M[kind]) / thick, 0.0f, 1.0f);
        float reach = max(part, ahead);
        float footprint = max(ray.spread * t, 0.25f * reach);
        if (is_flat) {
            // A pixel, as long as it lies on a sheet seen from the side.
            footprint = ray.spread * (start + 0.5f * way) * clamp(way / thick, 1.0f, 6.0f);
            reach = 4.0f * footprint;
        }
        float patches = sheet_patches(kind, at, footprint);
        vec2 both = sheet_density(kind, at, up, patches, amount, footprint, level * reach);
        float density = both.x * begins;
        vec3 lit = last_light;
        if (density > 0.0f) {
            float depth = SHEET_DEPTH[kind] * max(both.y, density);
            float above = depth * (1.0f - up);
            float crest = smoothstep(0.25f, 1.0f, both.y);
            if (puffs) {
                // What stands between here and the sun, by how high the cloud is there.
                vec3 there = at + light.to_sun * to_sun;
                float up_there = (there.z - SHEET_BASE_M[kind]) / thick;
                float top = sheet_puff(kind, at, patches, amount, footprint, level * reach).top;
                float top_there = sheet_puff(kind, there, patches, amount,
                                             max(footprint, 0.3f * to_sun), level * reach)
                                      .top;
                // No higher than the sheet goes, however much cloud there is.
                above = SHEET_DEPTH[kind] *
                        (0.45f * clamp(min(top, 1.0f) - up, 0.0f, 1.0f) +
                         0.75f * clamp(min(top_there, 1.0f) - up_there, 0.0f, 1.0f));
                depth = max(depth, above);
                crest = exp(-0.12f * above);
            } else if (!is_flat) {
                above *= mix(1.5f, 0.7f, crest);
            }
            lit = sheet_lit(kind, above, depth, crest, light);
            if (last <= 0.0f) {
                last_light = lit;
            }
        }
        float through = exp(-sigma * 0.5f * (last + density) * part);
        float weight = seen.transmittance * (1.0f - through);
        seen.light = seen.light + (last_light + lit) * (0.5f * weight);
        middle += weight * (t - 0.5f * part);
        opacity += weight;
        if (weight > 0.002f) {
            seen.farthest = t;
        }
        seen.transmittance *= through;
        last = density;
        last_light = lit;
        if (seen.transmittance < 0.01f) {
            // What is left would look about the same.
            seen.light = seen.light + lit * seen.transmittance;
            seen.transmittance = 0.0f;
            break;
        }
    }
    if (opacity > 0.0f) {
        seen.distance = middle / opacity;
    }
    return seen;
}

#ifdef __cplusplus
}  // namespace viper::render::gpu
#endif

#endif
