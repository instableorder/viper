// The clouds of --clouds-field weather (src/clouds_weather_pass.hpp): what the shaders that simulate
// them, those that store and light them, and the march share. x east, y north, z up, in metres from
// the corner of the square that repeats; z 0 is the clouds' base.
#ifndef VIPER_CLOUDS_WEATHER_GLSL
#define VIPER_CLOUDS_WEATHER_GLSL

#include "shared.h"

const float WEATHER_VOXEL_M = VIPER_WEATHER_TILE_M / float(VIPER_WEATHER_FIELD_SIZE);
const float WEATHER_LAYER_M = VIPER_WEATHER_FIELD_HIGH_M / float(VIPER_WEATHER_FIELD_LAYERS);

// Of firm cloud, per metre: for a view, and for light. Droplets scatter light mostly forwards, so it gets
// deeper into a cloud than a view does.
const float WEATHER_EXTINCTION = 0.12;
const float WEATHER_LIGHT_EXTINCTION = 0.055;

// Where a place is in the volumes that hold what was simulated, 0..1.
vec3 weather_place(vec3 at) {
    return vec3(at.xy / VIPER_WEATHER_TILE_M,
                (at.z + VIPER_WEATHER_FIELD_FLOOR_M) / VIPER_WEATHER_FIELD_HIGH_M);
}

vec3 weather_at(vec3 place) {
    return vec3(place.xy * VIPER_WEATHER_TILE_M,
                place.z * VIPER_WEATHER_FIELD_HIGH_M - VIPER_WEATHER_FIELD_FLOOR_M);
}

// Height of the high bank that belongs to `up` metres above the clouds' base: the one that begins
// there or somewhat below. Below all of them 0, the base itself.
float weather_bank(float up, float lowest_m, float gap_m, int levels) {
    if (lowest_m <= 0.0 || up < lowest_m - 120.0) {
        return 0.0;
    }
    return lowest_m + gap_m * clamp(floor((up - lowest_m + 120.0) / gap_m), 0.0, float(levels - 1));
}

// The field stores metres inside the cloud, about: 0.5 on its surface.
float weather_inside(float stored) { return (stored * 2.0 - 1.0) * VIPER_WEATHER_REACH_M; }

#endif
