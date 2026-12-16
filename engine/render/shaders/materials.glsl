// The bindless material table (src/material_table.hpp), set 2: textures by
// slot, fixed samplers, material records by index.
#ifndef VIPER_MATERIALS_GLSL
#define VIPER_MATERIALS_GLSL

#extension GL_EXT_nonuniform_qualifier : require
#include "shared.h"

layout(set = 2, binding = 0) uniform texture2D material_textures[];
layout(set = 2, binding = 1) uniform sampler material_samplers[VIPER_SAMPLER_COUNT];
layout(set = 2, binding = 2, std430) readonly buffer MaterialBlock {
    Material materials[];
};

// A texture of the table; the slot may differ between invocations.
vec4 material_texture(int slot, int samp, vec2 uv) {
    return texture(sampler2D(material_textures[nonuniformEXT(slot)], material_samplers[samp]), uv);
}

// The material's albedo at uv (its base colour if it has no texture).
vec3 material_albedo(uint index, vec2 uv) {
    Material m = materials[index];
    vec3 c = m.base_color.rgb;
    if (m.albedo >= 0) {
        c *= material_texture(m.albedo, m.sampler_id, uv).rgb;
    }
    return c;
}

#endif
