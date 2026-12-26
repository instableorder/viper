// EXPERIMENT. The clouds of Cloud Lab (https://github.com/lovisdotio/cloud-lab), Copyright (c) 2026
// Lovis Odin, MIT License (data/clouds-lab/LICENSE), over a wide field instead of one cloud.
// From its volume.glsl. Changed: the field repeats, so the noise frequencies are whole numbers of
// repeats; x east, y up, z north as there, but the volumes are stored with the height last.
#ifndef VIPER_CLOUDS_LAB_GLSL
#define VIPER_CLOUDS_LAB_GLSL

// Metres in one of its kilometres, 400 at the full size (its clouds are giants): the layer is six high.
#define LAB_UNIT_M (pc.layer.y / 6.0)
const float LAB_TILE = 204.8;     // the field repeats, units
const float LAB_HIGH = 6.4;       // height of the volumes, units
const float LAB_LOW = -0.5;       // where they begin
const float LAB_BASE_DOWN = 0.1;  // the layer's base, units above 0
const float LAB_EXTINCTION = 36.0;
const float LAB_EROSION = 1.15;
const vec3 LAB_OFFSET = vec3(0.37, 0.71, 0.13);
const float LAB_CELLS = 96.0;     // texels of the noise along a side
const float LAB_FIELD_CELL = 0.1; // units
const float LAB_LIGHT_CELL = 0.2;
const float LAB_CLEAR_CELL = 0.4;

float lab_freq(float f) { return round(f * LAB_TILE) / LAB_TILE; }
float sat(float v) { return clamp(v, 0.0, 1.0); }
vec3 lab_coord(vec3 p) { return vec3(p.x / LAB_TILE, p.z / LAB_TILE, (p.y - LAB_LOW) / LAB_HIGH); }
float mask(float d) { return smoothstep(-.018, .181, d); }
float cell(vec4 a) { return dot(a.gba, vec3(.64, .265, .095)) - .485; }

#endif
