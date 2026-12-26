// The cloud field's textures (src/clouds_pass.hpp, set 1) as clouds_shape.h reads them, for the
// march and for the shaders that fill the light volumes. CLOUDS_BASE_M and CLOUDS_SHAPE_M are the
// height of the layer's base and of the shape volume, defined by the includer.
#ifndef VIPER_CLOUDS_FIELD_GLSL
#define VIPER_CLOUDS_FIELD_GLSL

#include "clouds_light.h"

layout(set = 1, binding = 0) uniform sampler3D shape_volume;
layout(set = 1, binding = 1) uniform sampler2D cloud_map_image;
layout(set = 1, binding = 2) uniform sampler3D detail_volume;

float cloud_shape(vec3 at) {
    vec3 uvw = vec3(at.xy / VIPER_CLOUDS_TILE_M,
                    (at.z - CLOUDS_BASE_M + VIPER_CLOUDS_SHAPE_FLOOR_M) / CLOUDS_SHAPE_M);
    return (textureLod(shape_volume, uvw, 0.0).r * 2.0 - 1.0) * VIPER_CLOUDS_SHAPE_SPAN_M;
}

float cloud_near(vec3 at) {
    return textureLod(cloud_map_image, at.xy / VIPER_CLOUDS_MAP_M, 0.0).b;
}

vec2 cloud_map(vec3 at) {
    return textureLod(cloud_map_image, at.xy / VIPER_CLOUDS_MAP_M, 0.0).rg;
}

vec2 cloud_detail(vec3 at, float lod) {
    return textureLod(detail_volume, at, lod).rg;
}

float cloud_heads(vec3 at, float lod) {
    return textureLod(detail_volume, at, lod).b;
}

#endif
