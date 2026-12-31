// The shapes of low clouds: cumulus, and sheets of low heads. Functions of the place alone, but for what the shader that
// includes this says in wetter() and growth_at(), which also has the numbers, `pc`, and the map `places`
// (clouds::Place).
#ifndef VIPER_CLOUDS_LOW_SHAPES_GLSL
#define VIPER_CLOUDS_LOW_SHAPES_GLSL
#include "clouds_boxes.h"
#include "clouds_weather.glsl"
#include "clouds_weather_noise.glsl"

// How much there is left of what is so wide (m). Less than a voxel or two across it only makes noise: in a coarse field
// (HELD) there is its mean instead.
#ifdef HELD
float held(float wide) { return HELD(wide); }
// Rolls of a sheet that are so many times as wide as pc.deck says.
float roll_wide = 1.0;
#else
float held(float wide) { return 1.0; }
const float roll_wide = 1.0;
#endif

// How much wetter it is there near the ground than on average, in spreads. So clouds come in all sizes, and in groups.
float wetter(vec2 place);
// How well clouds grow in a part of the sky, 0 flat ones only .. 1 towers.
float growth_at(vec2 place);

// How far away from a crease a place is, 0 in it .. about 1, on a pattern of cells over the square.
float bulge(vec2 place, vec2 cells, int seed) {
    ivec3 n = ivec3(ivec2(max(round(cells), 1.0)), 64);
    // Round on top: cut off there it would be a floe.
    return 1.25 * tanh(1.7 * abs(smooth_noise(vec3(place * vec2(n.xy), 0.37), n, seed)));
}

const float BULGE_MEAN = 0.44;

// A deck that cools at its top turns over in long rolls. Heads are no more than swellings on them, and here
// and there lie smooth patches some km wide. x how far the top stands out, 0 in the seams .. about 1, y how
// thick the deck is there, 0..1.
vec2 rolls(vec2 place) {
    vec2 bent = place + 0.0075 * vec2(smooth_noise(vec3(place * 11.0, 0.3), ivec3(11, 11, 64), pc.seed + 421),
                                      smooth_noise(vec3(place * 11.0, 0.3), ivec3(11, 11, 64), pc.seed + 422)) +
                0.0022 * vec2(smooth_noise(vec3(place * 37.0, 0.3), ivec3(37, 37, 64), pc.seed + 423),
                              smooth_noise(vec3(place * 37.0, 0.3), ivec3(37, 37, 64), pc.seed + 424));
    // The wind that combs them does not blow the same way everywhere.
    bent += 0.16 * vec2(smooth_noise(vec3(place, 0.3), ivec3(1, 1, 64), pc.seed + 429), smooth_noise(vec3(place, 0.3), ivec3(1, 1, 64), pc.seed + 430)) +
            0.035 * vec2(smooth_noise(vec3(place * 3.0, 0.3), ivec3(3, 3, 64), pc.seed + 419), smooth_noise(vec3(place * 3.0, 0.3), ivec3(3, 3, 64), pc.seed + 420));
    float across = VIPER_WEATHER_TILE_M / pc.deck.x;
    float roll = mix(BULGE_MEAN, bulge(bent, across * vec2(1.0 / pc.deck.y, 1.0), pc.seed + 425), held(roll_wide * pc.deck.x));
    float head = mix(BULGE_MEAN, bulge(bent, across * vec2(2.1, 2.7), pc.seed + 426), held(roll_wide * 0.42 * pc.deck.x));
    float wrinkle = mix(BULGE_MEAN, bulge(bent, across * vec2(5.3, 6.4), pc.seed + 427), held(roll_wide * 0.17 * pc.deck.x));
    float calm = smooth_noise(vec3(place * vec2(11.0, 15.0), 0.6), ivec3(11, 15, 64), pc.seed + 428);
    // Where it turns over in heads rather than rolls there is hardly any smooth patch.
    float smooth_ones = mix(0.7, 0.26, smoothstep(1.6, 2.8, pc.deck.y));
    float rough = mix(smooth_ones, 1.0, smoothstep(-0.45, 0.15, calm));
    // The seams of smooth patches are faint, but not gone.
    float top = roll + (0.34 * head + 0.13 * wrinkle) * (0.35 + 0.65 * min(roll, 1.0));
    return vec2(0.62 + rough * (top - 0.62), mix(1.0, smoothstep(-0.05, 0.42, roll + 0.12 * head), rough));
}

// Broad swells that run through the lid over a deck, about -1 .. 1.
float swells(vec2 place) {
    return smooth_noise(vec3(place * vec2(7.0, 12.0), 0.2), ivec3(7, 12, 64), pc.seed + 406) +
           0.5 * smooth_noise(vec3(place * vec2(17.0, 29.0), 0.2), ivec3(17, 29, 64), pc.seed + 407);
}

vec2 way_from(vec2 place, vec2 middle) {
    vec2 off = place - middle;
    return (off - float(SQUARES) * round(off / float(SQUARES))) * VIPER_WEATHER_TILE_M;
}

// What low clouds are like at a place.
struct Low {
    float base;   // over that of the field (m)
    float depth;  // how far they reach up over that at most (m)
    float edge;   // how wet it has to be for a cumulus, in spreads: wetter()
    float tall;   // how high they grow over their radius
    float closed; // how much of the sky a sheet of low heads takes, 0: there is none, 1: all of it
    float deep;   // and how deep it is (m)
};
// What this share of a bell curve lies above, in spreads.
float edge_of(float share) {
    float s = clamp(share, 0.004, 0.95);
    return 4.91 * (pow(1.0 - s, 0.14) - pow(s, 0.14));
}
// Air is not equally moist everywhere: no two groups of clouds begin at quite the same height. By how much (m), up or down: some
// 100 ft from one to the next, at times 300.
float uneven_base(vec2 place) {
    return 130.0 * smooth_noise(vec3(place * 9.0, 0.4), ivec3(9, 9, 64), pc.seed + 745) + 70.0 * smooth_noise(vec3(place * 23.0, 0.4), ivec3(23, 23, 64), pc.seed + 746);
}
// The numbers of clouds::Place, as CloudsKit::map_texels lays them out.
vec4 place_low(vec2 place) { return textureLod(places, vec3(place / float(SQUARES), 0.0), 0.0); }   // heaps, tall, closed, base
vec4 place_deep(vec2 place) { return textureLod(places, vec3(place / float(SQUARES), 1.0), 0.0); }  // deep, mid_towers
vec4 place_mid(vec2 place) { return textureLod(places, vec3(place / float(SQUARES), 2.0), 0.0); }   // mid_closed, mid_base, mid_deep, banks
Low low_at(vec2 place) {
    vec4 p = place_low(place);
    // Where there are to be hardly any the last ones shrink away: edge_of alone leaves a few in any sky.
    float edge = edge_of(p.x) + 6.0 * (1.0 - smoothstep(0.0, 0.02, p.x));
    return Low(p.w, pc.depth, edge, p.y, p.z, place_deep(place).x);
}

// What a place is to a cumulus.
struct Shape {
    float inside;  // metres, about, below 0 outside
    float crisp;   // clouds_weather.glsl
};

// Cumulus are balls on balls (after Bouthors and Neyret, "Modeling Clouds Shape", 2004): a cloud is a bundle of turrets on
// one flat base, each of those a pile of bubbles, every bubble carries lobes, a few wide and many narrow ones, and those
// carry knobs. None is blended into the next: sharp creases between round heads are what makes them puffs, soft joints
// look molten. Where a bubble has just come up they stand far out and are crisp, below and on older ones less so.
const int LOBES = 18;             // on a bubble
const int KNOBS = 12;             // on a lobe
const float BALL_WIDEST = 0.62;   // over the radius of the one it is on
// Narrower ones (m) are in the tile (clouds_weather_noise.comp).
#ifndef KNOB_LEAST_M
#define KNOB_LEAST_M 34.0
#endif

float crisp_of(float crown) { return mix(0.45, 1.0, crown); }

// Ball number `i` of `count` on one of radius 1: its middle, and how wide it is. Few are wide, many narrow.
vec4 ball_on(int i, int count, uint seed) {
    uint h = mix_bits(seed + uint(i) * 0x9e3779b9u);
    vec3 r = vec3(h & 1023u, h >> 10 & 1023u, h >> 20 & 1023u) / 1023.0;
    float z = 1.0 - 1.62 * (float(i) + 0.1 + 0.8 * r.x) / float(count);
    float turn = 2.39996 * float(i) + 1.2 * r.y + float(seed & 255u);
    return vec4(sqrt(max(1.0 - z * z, 0.0)) * vec2(cos(turn), sin(turn)), z, min(0.26 * pow(r.z + 0.02, -0.38), BALL_WIDEST));
}

void add(float inside, float crown, inout Shape cloud) {
    if (inside > cloud.inside) {
        cloud = Shape(inside, crisp_of(crown));
    }
}

// How far from the middle of a ball `wide` metres in radius that of a knob on it is, `w` in radius: it stands out farther
// where the cloud is fresh. The narrowest only just: two voxels wide they would not be round.
float knob_middle(float wide, float w, float top) {
    return wide - (1.0 - mix(0.30, 0.62, top) * smoothstep(0.7 * KNOB_LEAST_M, 2.0 * KNOB_LEAST_M, w)) * w;
}

// Wide knobs, as on large clouds, carry narrower ones: else there would be nothing between them and the tile.
void add_bubble(vec3 at, float radius, float fresh, uint seed, inout Shape cloud) {
    if (2.0 * radius - length(at) <= cloud.inside) {
        return;
    }
    add(radius - length(at), 0.6 * fresh, cloud);
#ifdef FAR_OFF_M
    // Its widest lobe with what that carries reaches some 0.75 times its radius over it.
    if (1.75 * radius - length(at) < -FAR_OFF_M) {
        add(1.75 * radius - length(at), 0.6 * fresh, cloud);
        return;
    }
#endif
    if (held(BALL_WIDEST * radius) <= 0.0) {
        // They would be lost between the voxels: as wide as with them it is all the same.
        add(1.12 * radius - length(at), 0.8 * fresh, cloud);
        return;
    }
    for (int i = 0; i < LOBES; ++i) {
        vec4 on = ball_on(i, LOBES, seed);
        float crown = fresh * mix(0.45, 1.0, smoothstep(-0.3, 0.5, on.z));
        float wide = on.w * radius;
        // How far it stands out, over its own radius: it hangs over what is below it.
        vec3 from = at - (radius - (1.0 - mix(0.32, 0.88, crown)) * wide) * on.xyz;
        float far = length(from);
        if ((1.0 + BALL_WIDEST) * wide - far <= cloud.inside) {
            continue;
        }
        add(wide - far, crown, cloud);
        uint own = mix_bits(seed ^ uint(i + 77));
        for (int k = 0; k < KNOBS && wide * BALL_WIDEST > KNOB_LEAST_M; ++k) {
            vec4 knob = ball_on(k, KNOBS, own);
            float w = knob.w * wide;
            if (w <= KNOB_LEAST_M) {
                continue;
            }
            float top = crown * mix(0.7, 1.0, smoothstep(-0.6, 0.4, knob.z));
            vec3 there = from - knob_middle(wide, w, top) * knob.xyz;
            float off = length(there);
            add(w - off, top, cloud);
            if (w * BALL_WIDEST <= KNOB_LEAST_M || (1.0 + 0.6 * BALL_WIDEST) * w - off <= cloud.inside) {
                continue;
            }
            uint its = mix_bits(own ^ uint(k + 191));
            for (int m = 0; m < KNOBS; ++m) {
                vec4 small = ball_on(m, KNOBS, its);
                float v = small.w * w;
                if (v > KNOB_LEAST_M) {
                    float up = top * mix(0.7, 1.0, smoothstep(-0.6, 0.4, small.z));
                    add(v - length(there - knob_middle(w, v, up) * small.xyz), up, cloud);
                }
            }
        }
    }
}

// A turret on the base, `off` metres from its middle there: a pile of bubbles, widest at its foot, that bends down the
// wind. `fresh`: 1 it still grows, 0 it dissolves. `rags`: bumps without creases, 900 m and 240 m wide. `inside`: how far
// inside others the place lies already: what is hidden in those need not be looked at.
Shape turret(vec2 off, float up, float radius, float tall, float fresh, uint seed, vec2 rags, float inside) {
    float box = max(length(off) - 1.6 * radius - 0.2 * max(up, 0.0), up - 1.15 * tall);
    if (box > 250.0) {
        return Shape(-box, WEATHER_TORN);
    }
    vec4 r = vec4(seed & 255u, seed >> 8 & 255u, seed >> 16 & 255u, seed >> 24) / 255.0;
    // Few, or they fill up what is hollow between them.
    int bubbles = int(clamp(2.5 + 1.3 * tall / radius, 3.0, 8.0));
    float torn = 1.0 - smoothstep(0.0, 0.25, fresh);
    float rough = torn * 0.3 * min(radius, 420.0) * (rags.y - 0.5);
    Shape cloud = Shape(inside - max(rough, 0.0) - 1.0, 0.5);
    for (int i = 0; i < bubbles && cloud.inside < 160.0; ++i) {
        uint h = mix_bits(seed + uint(i) * 0x85ebca6bu);
        vec4 b = vec4(h & 255u, h >> 8 & 255u, h >> 16 & 255u, h >> 24) / 255.0;
        float q = float(i) / float(bubbles - 1);
        // Its head is wider than what carries it and hangs over it.
        float head = i == bubbles - 1 ? smoothstep(0.9, 1.6, tall / radius) : 0.0;
        float wide = radius * (1.0 - 0.10 * sin(3.1416 * q));
        float bubble = wide * mix(mix(0.50, 0.78, b.x), 0.98, head);
        // Those at the foot lie side by side and are cut in half by the base: so it is flat and wide. Higher up each rests
        // on those below. Low clouds are caps of bubbles whose middle lies under the base.
        float top = tall - 1.3 * bubble;
        float raised = clamp((q - 0.25) / 0.75, 0.0, 1.0);
        float high = mix(min(-0.1 * bubble, top), top, raised);
        float turn = 2.39996 * float(i) + 1.5 * b.y + 6.2832 * r.x;
        vec2 aside = min(wide - bubble, mix(2.0, 0.6, smoothstep(0.0, 0.3, raised)) * bubble) * sqrt(b.z) * vec2(cos(turn), sin(turn)) +
                     vec2(0.45 * bubble * raised * raised * smoothstep(1.0, 2.0, tall / radius), 0.0);
        // What came up last is on top. Here and there a fresh one breaks out of the flank.
        float age = q > 0.6 ? 1.0 : b.w < 0.35 ? 0.95 : 0.30 + 0.45 * b.w;
        add_bubble(vec3(off - aside, up - high), bubble, age * fresh, h, cloud);
    }
    return Shape(cloud.inside + rough, mix(cloud.crisp, WEATHER_TORN, torn));
}

// The turrets of a cloud: how high they reach, over the highest, how far they stand from its middle and how wide they are,
// over its radius. Three are high and stand apart, with deep clefts between their heads, the others lean on those.
const float TURRET_HIGH[6] = float[6](1.0, 0.82, 0.64, 0.42, 0.33, 0.26);
const float TURRET_AWAY[6] = float[6](0.44, 0.50, 0.54, 0.74, 0.76, 0.80);
const float TURRET_WIDE[6] = float[6](0.46, 0.43, 0.40, 0.36, 0.34, 0.32);

// Level below, but round at its edge: cut off sharp it is a plate from below, and many are a pile of them.
Shape on_level(Shape cloud, float below, float up) {
    const float round_m = 24.0;
    float mine = clamp(0.5 + 0.5 * (below - cloud.inside) / round_m, 0.0, 1.0);
    return Shape(mix(below, cloud.inside, mine) - round_m * mine * (1.0 - mine), min(cloud.crisp, mix(0.36, 1.0, smoothstep(0.0, 130.0, up))));
}

// Their bases lie at many heights: each has a level of its own. That of one that dissolves is frayed.
Shape on_own(Shape cloud, float over, float fresh, vec2 rags) { return on_level(cloud, over + 15.0 + 45.0 * (1.0 - fresh) * rags.y, over); }

// Cumulus: a tower with shoulders and a wide foot. The wetter the place the more of them there are, and the higher they
// grow; most stay flat. The highest still grows, the lower the older they are; small clouds are mostly old, and some
// dissolve.
Shape cumulus(vec3 at, float up, vec2 rags) {
    vec2 place = at.xy / VIPER_WEATHER_TILE_M;
    // The grid they stand on is bent, or a sky full of them shows it as rows.
    place += (vec2(smooth_noise(vec3(place * 10.0, 0.3), ivec3(10, 10, 64), pc.seed + 721), smooth_noise(vec3(place * 10.0, 0.3), ivec3(10, 10, 64), pc.seed + 722)) * 480.0 +
              vec2(smooth_noise(vec3(place * 21.0, 0.3), ivec3(21, 21, 64), pc.seed + 723), smooth_noise(vec3(place * 21.0, 0.3), ivec3(21, 21, 64), pc.seed + 724)) * 220.0) / VIPER_WEATHER_TILE_M;
    Shape all = Shape(-1.0e4, 0.5);
    for (int size = 0; size < 3; ++size) {
        float apart = pc.heaps.x * (size == 0 ? 0.46 : size == 1 ? 0.25 : 0.135);
        if (size > 0 && held(0.78 * apart) <= 0.0) {
            break;
        }
        int cells = int(round(VIPER_WEATHER_TILE_M / apart));
        // They lean down the wind.
        vec2 foot = place - vec2(0.12 * max(up, 0.0) / VIPER_WEATHER_TILE_M, 0.0);
        ivec2 corner = ivec2(floor(foot * float(cells) - 0.5));
        for (int k = 0; k < 4; ++k) {
            ivec2 c = corner + ivec2(k & 1, k >> 1);
            uint h = cell_hash(wrapped(ivec3(c, size + 9), ivec3(cells, cells, 64)), pc.seed + 701);
            vec4 r = vec4(h & 255u, h >> 8 & 255u, h >> 16 & 255u, h >> 24) / 255.0;
            vec2 middle = (vec2(c) + 0.5 + 0.44 * (r.xy - 0.5)) / float(cells);
            Low here = low_at(middle);
            float over = up - here.base;
            float here_wet = wetter(middle) - here.edge - (size == 0 ? 0.0 : size == 1 ? 0.12 : 0.2);
            if (here_wet <= 0.0 || r.z >= (size == 0 ? 0.85 : 0.35) + here_wet) {
                continue;
            }
            float r5 = fract(13.0 * r.x + 7.0 * r.y);
            float radius = apart * mix(0.30, 0.48, r.w);
            float grown = growth_at(middle) * smoothstep(0.0, 0.7, here_wet);
            float vigour = fract(11.0 * r.y + 5.0 * r.w);
            float tall = min(radius * (0.45 + 0.35 * r5 + here.tall * grown * (0.2 + 1.7 * vigour * vigour)), 1.5 * here.depth);
            // One that has just come up is small: a sky that changes has no clouds that are suddenly there.
            float born = smoothstep(0.0, 0.45, min(here_wet, (size == 0 ? 0.85 : 0.35) + here_wet - r.z));
            radius *= mix(0.22, 1.0, born);
            tall *= mix(0.12, 1.0, born);
            float fresh = smoothstep(0.30, 0.55, fract(5.0 * r.z + 3.0 * r.w) + 0.7 * grown + (size == 0 ? 0.45 : size == 1 ? 0.15 : -0.15));
            // The base of an old one has dried out: it lies higher.
            float raised = box_uneven(here.base) * (uneven_base(middle) + 30.0 * (r5 - 0.5) + 45.0 * (1.0 - fresh));
            over -= raised;
            // Lobes and what bends them stand some 280 m out over that.
            tall = box_fitted(tall, max(VIPER_BOX_CLOUDS_TOP_M - 280.0 - here.base - raised, 200.0));
            // What grows high grows wide.
            radius = max(radius, min(tall / 2.3, 0.50 * apart));
            tall = min(tall, 2.6 * radius);
            vec2 off = way_from(foot, middle);
            if (size < 2) {
                // The foot of all of it.
                Shape one = turret(off, over, radius, min(0.24 * radius, 0.5 * tall), 0.8 * fresh, mix_bits(h ^ 0x5bd1e995u), rags, all.inside);
                all = one.inside > all.inside ? on_own(one, over, fresh, rags) : all;
            }
            // Heads some hundred metres wide, no two at the same height: the highest in the middle, side by side, lower ones
            // farther out all around them. Of a flat cloud they are more alike.
            int many = held(0.8 * radius) <= 0.0 ? 1 : size == 0 ? 6 : size == 1 ? 4 : 2;
            float steep = smoothstep(0.7, 1.6, tall / radius);
            for (int n = 0; n < many; ++n) {
                uint own = mix_bits(h + uint(n) * 0xc2b2ae35u);
                vec3 o = vec3(own & 255u, own >> 8 & 255u, own >> 16 & 255u) / 255.0;
                float low = float(n) / float(many);
                float turn = 2.39996 * float(n) + 6.2832 * r.x + 0.5 * o.x;
                float share = (many == 2 ? 0.62 : mix(mix(0.46, 0.36, low), TURRET_WIDE[n], steep)) * mix(0.88, 1.12, o.y);
                vec2 beside = mix(n == 0 ? 0.0 : TURRET_AWAY[n], TURRET_AWAY[n], steep) * mix(0.88, 1.12, o.z) * radius * vec2(cos(turn), sin(turn));
                float lower = mix(1.0 - 0.62 * low, TURRET_HIGH[n], steep) * mix(0.88, 1.0, o.x);
                Shape one = turret(off - beside, over, share * radius, lower * tall, fresh * (low < 0.6 ? 1.0 : 0.8), own, rags, all.inside);
                all = one.inside > all.inside ? on_own(one, over, fresh, rags) : all;
            }
        }
    }
    return all;
}

float domes_m(vec3 at, float wide, int seed) {
    int cells = int(round(VIPER_WEATHER_TILE_M / wide));
    return domes(at * (float(cells) / VIPER_WEATHER_TILE_M), ivec3(cells), pc.seed + seed);
}

vec3 folds(vec3 there, int cells, int seed) {
    vec3 p = there * float(cells);
    return vec3(smooth_noise(p, ivec3(cells), pc.seed + seed), smooth_noise(p, ivec3(cells), pc.seed + seed + 1), smooth_noise(p, ivec3(cells), pc.seed + seed + 2));
}

// Low round heads side by side, of four sizes: about 1 on top, a little below 0 where they meet.
vec4 low_heads(vec3 at) {
    const vec4 wide = vec4(900.0, 420.0, 215.0, 110.0);
    const vec4 mean = vec4(0.18);
    vec4 heads = mean;
    for (int i = 0; i < 4; ++i) {
        float left = held(wide[i]);
        if (left > 0.0) {
            vec3 there = at + (i == 0 ? 500.0 : i == 1 ? 0.0 : i == 2 ? 700.0 : 300.0);
            heads[i] = mix(mean[i], max(domes_m(there, wide[i], i == 0 ? 710 : 713 + i), -0.3), left);
        }
    }
    return heads;
}

// Small towers half way up (altocumulus castellanus): bands of thin cloud along the wind, all on one level. Out of parts of them turrets
// rise in rows, small ones and a few high ones; the rest stays flat. `closed`: Place::mid_closed, `deep`: how high the highest reach (m).
// How far inside of a band a place is, below 0 outside. The bands bend, and no two are as wide.
float in_band(vec2 place, float closed) {
    vec2 bent = place + vec2(0.0, 0.020 * smooth_noise(vec3(place * 6.0, 0.4), ivec3(6, 6, 64), pc.seed + 775) + 0.006 * smooth_noise(vec3(place * 17.0, 0.4), ivec3(17, 17, 64), pc.seed + 776));
    float wavy = 0.95 * smooth_noise(vec3(bent * vec2(8.0, 27.0), 0.4), ivec3(8, 27, 64), pc.seed + 771) +
                 0.60 * smooth_noise(vec3(bent * vec2(23.0, 71.0), 0.4), ivec3(23, 71, 64), pc.seed + 772) +
                 0.65 * smooth_noise(vec3(place * 5.0, 0.4), ivec3(5, 5, 64), pc.seed + 773);
    return wavy - mix(1.24, -0.86, smoothstep(0.22, 0.80, closed));
}
Shape small_towers(vec3 at, float up, float closed, float deep, vec2 rags) {
    vec2 place = at.xy / VIPER_WEATHER_TILE_M;
    float band = in_band(place, closed);
    if (band < -0.45) {
        return Shape(-1.0e4, 0.2);
    }
    // What they stand on: thin, with shallow heads.
    vec4 heads = low_heads(at) - 0.3;
    float left = smoothstep(-0.05, 0.45, band);
    float lift = dot(heads, vec4(20.0, 30.0, 26.0, 18.0));
    float top = 34.0 + 55.0 * left + lift;
    float level = up + 10.0 + 14.0 * rags.y + 0.45 * lift;
    float aside = 700.0 * band + 45.0 * heads.y + 40.0 * heads.z + 26.0 * rags.y;
    Shape all = Shape(min(min(aside, level), 0.85 * (top - up)), mix(0.26, 0.48, left));
    for (int size = 0; size < 4; ++size) {
        float apart = size == 0 ? 1250.0 : size == 1 ? 700.0 : size == 2 ? 400.0 : 230.0;
        if (held(0.7 * apart) <= 0.0) {
            break;
        }
        int cells = int(round(VIPER_WEATHER_TILE_M / apart));
        vec2 foot = place - vec2(0.18 * max(up, 0.0) / VIPER_WEATHER_TILE_M, 0.0);  // they lean down the wind
        ivec2 corner = ivec2(floor(foot * float(cells) - 0.5));
        for (int k = 0; k < 4; ++k) {
            ivec2 c = corner + ivec2(k & 1, k >> 1);
            uint h = cell_hash(wrapped(ivec3(c, size + 5), ivec3(cells, cells, 64)), pc.seed + 774);
            vec4 r = vec4(h & 255u, h >> 8 & 255u, h >> 16 & 255u, h >> 24) / 255.0;
            vec2 middle = (vec2(c) + 0.5 + 0.60 * (r.xy - 0.5)) / float(cells);
            // Air rises in some parts of a band only, some km long.
            float rises = smoothstep(-0.22, 0.22, smooth_noise(vec3(middle * vec2(15.0, 24.0), 0.6), ivec3(15, 24, 64), pc.seed + 777));
            float there = in_band(middle, closed);
            // Small ones stand beside the bands, too.
            float room = clamp(2.2 * (there + (size < 2 ? 0.03 : 0.14)), 0.0, 0.80) * mix(size < 2 ? 0.0 : 0.10, 1.0, rises);
            if (r.z >= room) {
                continue;
            }
            float r5 = fract(13.0 * r.x + 7.0 * r.y);
            float born = smoothstep(0.0, 0.25, room - r.z);
            float radius = apart * mix(0.16, 0.34, r.w) * mix(0.4, 1.0, born);
            // Higher than wide, a few by far.
            float tall = min(radius * (1.3 + 2.6 * r5 * r5) * mix(0.45, 1.0, born * rises) + 40.0, 0.85 * deep);
            // Many of the small ones dissolve already.
            float fresh = smoothstep(0.0, 0.7, fract(5.0 * r.z + 3.0 * r.w) + (size == 0 ? 0.4 : size == 1 ? 0.25 : 0.0));
            Shape one = turret(way_from(foot, middle), up, radius, tall, fresh, h, rags, all.inside);
            all = one.inside > all.inside ? on_level(one, level, up) : all;
        }
    }
    return all;
}

// The same where it opens: the seams between its rolls widen until patches of it stand alone, thinner towards their rims.
Shape opened(vec3 at, float up_field) {
    vec2 place = at.xy / VIPER_WEATHER_TILE_M;
    Low here = low_at(place);
    // Where the air is wetter it opens last. One so deep that it rains has no gaps.
    float gap = mix(1.75, -0.35, smoothstep(0.22, 0.80, here.closed)) - 0.30 * clamp(wetter(place), -1.6, 1.6) - 0.4 * smoothstep(700.0, 1600.0, here.deep);
    if (here.closed < VIPER_BOX_CLOSED_LEAST || gap > 1.5) {
        return Shape(-1.0e4, 0.2);
    }
    // Air that lies still under a lid is alike far and wide: one that is closed is nearly level.
    float up = up_field - here.base - mix(1.0, 0.3, smoothstep(0.50, 0.80, here.closed)) * box_uneven(here.base) * uneven_base(place);
#ifdef FAR_OFF_M
    // What it reaches at most: its swells, rolls and heads all at their highest.
    float above = up - here.deep - 1.5 * pc.deck.w - 0.7 * pc.deck.z - 105.0;
    float off = max(0.85 * above, -40.0 - up);
    if (off > FAR_OFF_M) {
        return Shape(-off, 0.4);
    }
#endif
    vec2 roll = rolls(place);
    vec4 heads = low_heads(at) - 0.3;
    float lift = dot(heads, vec4(50.0, 48.0, 32.0, 17.0)) * mix(0.35, 1.0, roll.y);
    float body = roll.x + 0.10 * heads.y + 0.06 * heads.z - max(gap, -0.2);
    float left = smoothstep(-0.05, 0.75, body);  // of its depth
    float top = (here.deep + pc.deck.w * swells(place) + pc.deck.z * (roll.x - 0.62)) * mix(0.30, 1.0, left) + lift * mix(0.5, 1.0, left);
    // From one that rains hangs a curtain: its underside is all but even.
    float calm = 1.0 - 0.75 * smoothstep(700.0, 1600.0, here.deep);
    float base = (0.45 * pc.deck.z * (1.0 - roll.y) * step(gap, 0.0) - 0.25 * lift) * calm + 60.0 * (1.0 - left);
    float aside = body * 0.42 * pc.deck.x;
    float crest = smoothstep(-0.4, 0.5, heads.y + 0.5 * heads.z);
    float crisp = mix(0.45, mix(0.5, 1.0, crest), smoothstep(40.0, 200.0, up - base));
    float inside = min(0.85 * (top - up), up - base);
    // Where it opens there is more going on in it: patches that stand alone bulge like cumulus, and have firmer rims.
    float open = smoothstep(-0.10, 0.35, gap);
    float bulging = mix(crisp, max(crisp, 0.68), open);
    return Shape(gap > -0.2 ? min(inside, aside) : inside, mix(0.22, bulging, min(roll.y, mix(0.35, 0.46, open) + left)));
}

#endif
