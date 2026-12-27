// The clouds of --clouds-field weather (src/clouds_weather_pass.hpp): what the shaders that make them,
// those that light them, and the march share. x east, y north, z up, in metres from
// the corner of the square that repeats; z 0 is the clouds' base.
#ifndef VIPER_CLOUDS_WEATHER_GLSL
#define VIPER_CLOUDS_WEATHER_GLSL

#include "shared.h"

const float WEATHER_VOXEL_M = VIPER_WEATHER_TILE_M / float(VIPER_WEATHER_FIELD_SIZE);
const float WEATHER_LAYER_M = VIPER_WEATHER_FIELD_HIGH_M / float(VIPER_WEATHER_FIELD_LAYERS);

// Of a gram of droplets in a kilogram of air, per metre: for a view, and for light. Droplets scatter
// light mostly forwards, so it gets deeper into a cloud than a view does.
const float WEATHER_EXTINCTION = 0.15;
const float WEATHER_LIGHT_EXTINCTION = 0.07;

const float WEATHER_NOISE_MOST = 5.0;  // of the tile of small eddies

// Where a place is in the volumes, 0..1.
vec3 weather_place(vec3 at) {
    return vec3(at.xy / VIPER_WEATHER_TILE_M,
                (at.z + VIPER_WEATHER_FIELD_FLOOR_M) / VIPER_WEATHER_FIELD_HIGH_M);
}

vec3 weather_at(vec3 place) {
    return vec3(place.xy * VIPER_WEATHER_TILE_M,
                place.z * VIPER_WEATHER_FIELD_HIGH_M - VIPER_WEATHER_FIELD_FLOOR_M);
}

// The field holds how much more water there is than the air can hold (g/kg), in finer steps the closer
// it is to none, and how strong eddies 20 m wide are there, on average, that it does not hold.
float weather_excess(float stored) {
    float x = 2.0 * stored - 1.0;
    return VIPER_WEATHER_WATER_MOST * x * (0.25 + 0.75 * abs(x));
}
float weather_stored(float excess) {
    float x = (sqrt(0.0625 + 3.0 * abs(excess) / VIPER_WEATHER_WATER_MOST) - 0.25) / 1.5;
    return 0.5 + 0.5 * sign(excess) * x;
}
float weather_fray(float stored) { return stored * stored; }

// How far eddies smaller than `foot` metres change the water here and there: half as many times
// narrower, 0.7 times as strong.
float weather_unseen(float fray, float foot) { return fray * sqrt(0.255 * max(foot, 2.5)); }

// The droplets (g/kg) in a place where the water beyond what the air holds is `excess` on average and
// changes by `unseen` here and there: some of it may be cloud where the average is none.
float weather_water(float excess, float unseen) {
    if (excess >= unseen) {
        return excess;
    }
    float over = max(excess + unseen, 0.0);
    return over * over / (4.0 * max(unseen, 1.0e-6));
}

#endif
