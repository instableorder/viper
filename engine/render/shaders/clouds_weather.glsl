// The clouds (src/clouds_weather_pass.hpp): what the shaders that make them,
// those that light them, and the march share. x east, y north, z up, in metres from
// the corner of the square that repeats; z 0 is the clouds' base.
#ifndef VIPER_CLOUDS_WEATHER_GLSL
#define VIPER_CLOUDS_WEATHER_GLSL

#include "shared.h"

// `air`, for all below (clouds::AirBox): x how high the volumes reach (m), y how wide a voxel of the field
// is (m), z above which height over the clouds' base the upper storey begins, w how much clear air under
// it is left out (m). A lone storm would stand in every repeat of the square: with WEATHER_LONE as z
// there is one in every other along each axis, and in the rest the clouds end at the height w and leave
// its place open.
const float WEATHER_LONE = 2.0e6;
const vec2 WEATHER_LONE_AT = vec2(0.36, 0.5) * VIPER_WEATHER_TILE_M;

// Of a gram of droplets in a kilogram of air, per metre: for a view, and for light. Droplets scatter
// light mostly forwards, so it gets deeper into a cloud than a view does.
const float WEATHER_EXTINCTION = 0.20;
const float WEATHER_LIGHT_EXTINCTION = 0.095;
const float WEATHER_THROWN_EXTINCTION = 0.029;  // for light that goes every way (clouds_weather_thrown.comp)

const float WEATHER_NOISE_MOST = 5.0;  // of the tile of small eddies

const float WEATHER_MOIST = 0.9;  // air that lacks less water than this is about to be cloud (g/kg)

#ifdef CLOUD_BOXES
#include "clouds_boxes.h"
// Before this is included BOXES_MIDDLE is the middle of all boxes in the field (m), and BOXES_WHOLE is defined if a box is used
// up to its edge: for light in it, which has to be right when it gets to where it is seen.
//
// The box that a place lies in, and how much of the next one there is already. Coarser boxes also stand in for what is
// read coarsely, `foot` metres at once: there are no mips.
int weather_box = 0;
float weather_next = 0.0;
float weather_far(vec3 at) {
    vec2 off = abs(at.xy - BOXES_MIDDLE);
#ifdef BOXES_WHOLE
    off *= VIPER_BOX_USED / 0.49;
#endif
    return max(off.x, off.y);
}
#ifdef NEAR
bool weather_close = true;  // as far as the eyes march there is only the first box: they need not choose
#endif
void weather_enter(vec3 at, float foot) {
#ifdef NEAR
    if (weather_close) {
        weather_box = foot < 1.5 * VIPER_BOX_WIDE_M / float(VIPER_BOX_SIZE) ? 0 : 1;
        weather_next = 0.0;
        return;
    }
#endif
    float far = weather_far(at);
    weather_box = max(box_of(far), min(int(log2(max(foot / (VIPER_BOX_WIDE_M / float(VIPER_BOX_SIZE)), 1.0)) + 0.5), VIPER_BOXES - 1));
    weather_next = box_next(weather_box, far);
}
vec4 weather_air(vec4 air) { return vec4(VIPER_BOX_HIGH_M, box_voxel(weather_box), 1.0e6, 0.0); }

// Where a place is in a box's part of a volume, 0..1. Not so close to its first and last layer that there would be some of the
// box beside it.
vec3 box_place(vec3 at, float wide, int first, int layers, int all) {
    float up = (at.z + VIPER_WEATHER_FIELD_FLOOR_M) * (float(layers) / VIPER_BOX_HIGH_M);
    return vec3(at.xy / wide, (float(first) + clamp(up, 0.5, float(layers) - 0.5)) / float(all));
}
vec3 box_field_place(int box, vec3 at) { return box_place(at, box_wide(box), box_first(box), box_layers(box), VIPER_BOX_LAYERS); }
vec3 box_light_place(int box, vec3 at) { return box_place(at, box_wide(box), box_light_first(box), box_light_layers(box), VIPER_BOX_LIGHT_LAYERS); }
// The middle of a cell of a box, of all those that repeat the one that is closest to the middle.
vec2 box_at(int box, ivec2 cell, int size) {
    vec2 at = (vec2(cell) + 0.5) * (box_wide(box) / float(size));
    return at + box_wide(box) * round((BOXES_MIDDLE - at) / box_wide(box));
}

// How high above the clouds' base the middle of such a layer of the volumes of light is.
float box_light_up(int box, int layer) { return (float(layer) + 0.5) * (VIPER_BOX_HIGH_M / float(box_light_layers(box))) - VIPER_WEATHER_FIELD_FLOOR_M; }
// How far it is from there to the next cloud (clouds_boxes_clear.comp), as box `box` knows it.
float box_clear(sampler3D clear, int box, vec3 at) {
    const vec3 cells = vec3(VIPER_BOX_CLEAR_SIZE, VIPER_BOX_CLEAR_SIZE, VIPER_BOX_CLEAR_LAYERS);
    ivec3 c = ivec3(floor(vec3(at.xy / box_wide(box), (at.z + VIPER_WEATHER_FIELD_FLOOR_M) / VIPER_BOX_HIGH_M) * cells));
    c = ivec3(c.xy & (VIPER_BOX_CLEAR_SIZE - 1), clamp(c.z, 0, VIPER_BOX_CLEAR_LAYERS - 1) + box * VIPER_BOX_CLEAR_LAYERS);
    return texelFetch(clear, c, 0).r * (VIPER_WEATHER_CLEAR_M * float(1 << box));
}

// What the field holds at a place, on average over some `foot` metres.
vec2 weather_field(sampler3D field, vec4 air, vec3 at, float foot) {
    weather_enter(at, foot);
    vec2 f = textureLod(field, box_field_place(weather_box, at), 0.0).xy;
    return weather_next > 0.0 ? mix(f, textureLod(field, box_field_place(weather_box + 1, at), 0.0).xy, weather_next) : f;
}
// And the volumes of light.
vec4 weather_light(sampler3D light, vec4 air, vec3 at) {
    weather_enter(at, 0.0);
    vec4 l = textureLod(light, box_light_place(weather_box, at), 0.0);
    return weather_next > 0.0 ? mix(l, textureLod(light, box_light_place(weather_box + 1, at), 0.0), weather_next) : l;
}
float weather_no_storm(vec4 air, vec3 at) { return 0.0; }
#else
vec4 weather_air(vec4 air) { return air; }

// Where a place is in the volumes, 0..1.
vec3 weather_place(vec4 air, vec3 at) {
    at.z = at.z > air.z ? max(at.z - air.w, air.z) : at.z;
    return vec3(at.xy / VIPER_WEATHER_TILE_M,
                (at.z + VIPER_WEATHER_FIELD_FLOOR_M) / air.x);
}

vec3 weather_at(vec4 air, vec3 place) {
    float up = place.z * air.x - VIPER_WEATHER_FIELD_FLOOR_M;
    return vec3(place.xy * VIPER_WEATHER_TILE_M, up > air.z ? up + air.w : up);
}

// How much drier it is there than the field says (g/kg).
float weather_no_storm(vec4 air, vec3 at) {
    if (air.z < WEATHER_LONE) {
        return 0.0;
    }
    vec2 square = floor(at.xy / VIPER_WEATHER_TILE_M);
    if ((ivec2(square) & 1) == ivec2(0)) {
        return 0.0;
    }
    float off = distance(at.xy - square * VIPER_WEATHER_TILE_M, WEATHER_LONE_AT);
    return 9.0 * smoothstep(0.0, 500.0, at.z - air.w) + 5.0 * smoothstep(9500.0, 6500.0, off);
}

// The same for the volumes of light: these repeat with every second square if there is a lone storm.
float weather_light_tile(vec4 air) { return air.z < WEATHER_LONE ? 1.0 : 2.0; }
vec3 weather_light_place(vec4 air, vec3 at) {
    return weather_place(air, at) / vec3(vec2(weather_light_tile(air)), 1.0);
}
vec3 weather_light_at(vec4 air, vec3 place) {
    return weather_at(air, place * vec3(vec2(weather_light_tile(air)), 1.0));
}

// What the field holds at a place, on average over some `foot` metres. No coarser than this, or flat banks are thinner than a
// voxel is high.
vec2 weather_field(sampler3D field, vec4 air, vec3 at, float foot) {
    return textureLod(field, weather_place(air, at), min(log2(max(foot / air.y, 1.0)), 2.0)).xy;
}
vec4 weather_light(sampler3D light, vec4 air, vec3 at) { return textureLod(light, weather_light_place(air, at), 0.0); }
#endif

// The field holds how much more water there is than the air can hold (g/kg), in finer steps the closer
// it is to none, and how strong eddies as wide as a voxel are there, on average, that it does not hold.
float weather_excess(float stored) {
    float x = 2.0 * stored - 1.0;
    return VIPER_WEATHER_WATER_MOST * x * (0.25 + 0.75 * abs(x));
}
float weather_stored(float excess) {
    float x = (sqrt(0.0625 + 3.0 * abs(excess) / VIPER_WEATHER_WATER_MOST) - 0.25) / 1.5;
    return 0.5 + 0.5 * sign(excess) * x;
}
float weather_fray(float stored) { return stored * stored; }

// How far eddies smaller than `foot` metres change the water here and there: half as wide, 0.7 times as
// strong.
float weather_unseen(float voxel, float fray, float foot) { return fray * sqrt(5.1 * max(foot / voxel, 0.125)); }

// The droplets (g/kg) in a place where the water beyond what the air holds is `excess` on average and
// changes by `unseen` here and there: some of it may be cloud where the average is none.
float weather_water(float excess, float unseen) {
    if (excess >= unseen) {
        return excess;
    }
    float over = max(excess + unseen, 0.0);
    return over * over / (4.0 * max(unseen, 1.0e-6));
}

// Cumulus are stored as shapes, not as water: how far a place lies inside (m) over this, and how crisp the cloud
// is there: 0 smooth ice, WEATHER_TORN remains that dissolve, a half calm walls, 1 heads that still grow.
const float WEATHER_SHAPE_M = 120.0;
const float WEATHER_TORN = 0.09;

// How far the smallest heads (x) and wisps (y) move the rim of a shape, m; about twice that at most. The coarser a field the
// wider those are that it does not hold, but none stands out farther than that.
const float WEATHER_RELIEF_MOST = 80.0;
// Around the aircraft there is also cloud with a firm rim that is all but smooth, sheets that lie still: that crisp.
const float WEATHER_CALM_SHEET = 0.45;
// How much a cloud is one, going over into the torn rims of such sheets, but not into the walls of cumulus.
float weather_calm(float crisp) {
    float off = crisp - WEATHER_CALM_SHEET;
    return 1.0 - (off < 0.0 ? smoothstep(0.02, 0.14, -off) : smoothstep(0.015, 0.05, off));
}
vec2 weather_shape_relief(float voxel, float crisp) {
#ifdef CLOUD_BOXES
    float heads = mix(0.55, 1.25, smoothstep(0.5, 0.95, crisp)) * smoothstep(0.0, 0.35, crisp) * mix(0.2, 1.0, smoothstep(0.015, 0.05, abs(crisp - WEATHER_CALM_SHEET)));
    return min(voxel, WEATHER_RELIEF_MOST) * vec2(heads, min(2.4, 48.0 / voxel) * smoothstep(0.03, 0.08, crisp) * (1.0 - smoothstep(0.10, 0.42, crisp)));
#endif
    return min(voxel, WEATHER_RELIEF_MOST) * vec2(mix(0.55, 1.25, smoothstep(0.5, 0.95, crisp)) * smoothstep(0.0, 0.35, crisp), min(2.4, 48.0 / voxel) * smoothstep(0.03, 0.08, crisp) * (1.0 - smoothstep(0.10, 0.42, crisp)));
}

// The droplets (g/kg) `inside` metres within a shape, on average over `foot` metres. Growing cloud is full of
// them right behind its rim, one that dissolves is thin all through, and one sees far into its rim.
float weather_shape_water(float inside, float crisp, float up, float foot) {
    float firm = smoothstep(0.10, 0.42, crisp);
    float x = clamp((inside + 0.5 * foot) / (mix(mix(120.0, 34.0, firm), 8.0, smoothstep(0.42, 0.75, crisp)) + foot), 0.0, 1.0);
    // Air that rises gives up more and more water: the heads of towers are the densest. Also what dissolves is dense in its middle.
    float risen = mix(0.5, VIPER_WEATHER_SHAPE_WATER, smoothstep(0.0, 1800.0, up));
    return mix(0.25 * risen + 0.30 * smoothstep(90.0, 260.0, inside), risen, firm) * mix(x * x, x, firm);
}

// The droplets (g/kg) in a place that the field holds `f` for, on average over `foot` metres.
float weather_stored_water(vec4 air, float shapes, vec3 at, vec2 f, float foot) {
    float excess = weather_excess(f.x) - weather_no_storm(air, at);
    if (shapes > 0.0 && at.z <= air.z) {
        return weather_shape_water(excess * WEATHER_SHAPE_M, f.y, at.z, foot);
    }
    return weather_water(excess, weather_unseen(air.y, weather_fray(f.y), foot));
}

#endif
