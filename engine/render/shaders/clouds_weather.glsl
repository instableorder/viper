// The clouds of --clouds-field weather (src/clouds_weather_pass.hpp): what the shaders that make them,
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
float weather_unseen(vec4 air, float fray, float foot) { return fray * sqrt(5.1 * max(foot / air.y, 0.125)); }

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
const float WEATHER_SHAPE_WATER = 1.6;  // the most there is of it (g/kg)
const float WEATHER_TORN = 0.09;

// How far the smallest heads (x) and wisps (y) move the rim of a shape, m; about twice that at most.
vec2 weather_shape_relief(vec4 air, float crisp) {
    return air.y * vec2(mix(0.55, 1.25, smoothstep(0.5, 0.95, crisp)) * smoothstep(0.0, 0.35, crisp), min(2.4, 48.0 / air.y) * smoothstep(0.03, 0.08, crisp) * (1.0 - smoothstep(0.10, 0.42, crisp)));
}

// The droplets (g/kg) `inside` metres within a shape, on average over `foot` metres. Growing cloud is full of
// them right behind its rim, one that dissolves is thin all through, and one sees far into its rim.
float weather_shape_water(float inside, float crisp, float up, float foot) {
    float firm = smoothstep(0.10, 0.42, crisp);
    float x = clamp((inside + 0.5 * foot) / (mix(mix(120.0, 34.0, firm), 8.0, smoothstep(0.42, 0.75, crisp)) + foot), 0.0, 1.0);
    // Air that rises gives up more and more water: the heads of towers are the densest. Also what dissolves is dense in its middle.
    float risen = mix(0.5, WEATHER_SHAPE_WATER, smoothstep(0.0, 1800.0, up));
    return mix(0.25 * risen + 0.30 * smoothstep(90.0, 260.0, inside), risen, firm) * mix(x * x, x, firm);
}

// The droplets (g/kg) in a place that the field holds `f` for, on average over `foot` metres.
float weather_stored_water(vec4 air, float shapes, vec3 at, vec2 f, float foot) {
    float excess = weather_excess(f.x) - weather_no_storm(air, at);
    if (shapes > 0.0 && at.z <= air.z) {
        return weather_shape_water(excess * WEATHER_SHAPE_M, f.y, at.z, foot);
    }
    return weather_water(excess, weather_unseen(air, weather_fray(f.y), foot));
}

#endif
