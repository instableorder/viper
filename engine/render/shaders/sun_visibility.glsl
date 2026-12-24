// The sun shadow of the stress scene's solids on a surface: level choice and
// four comparison fetches laid along the pixel's long axis in the map (the
// CPU reference is stress_shadow.cpp: keep the two the same). Built with
// SUN_NARROW, SUN_TWO or SUN_MIXED it is a cheaper one (stress::SunFilter).
#ifndef VIPER_SUN_VISIBILITY_GLSL
#define VIPER_SUN_VISIBILITY_GLSL

#extension GL_EXT_texture_shadow_lod : require
#include "common.glsl"

#if defined(SUN_NARROW) || defined(SUN_MIXED)
const float k_sun_blend_share = VIPER_SUN_NARROW_SHARE;
#else
const float k_sun_blend_share = VIPER_SUN_BLEND_SHARE;
#endif
const float k_sun_min_stride = 0.75;  // between four fetches, texels

layout(set = 0, binding = 7) uniform sampler2DArrayShadow sun_maps;
layout(set = 0, binding = 8, std430) readonly buffer SunShadowBlock {
    SunShadow sun_shadow;
};

float sun_ramp(float x, float share) {
    return clamp((x - (1.0 - share)) / share, 0.0, 1.0);
}

int sun_fetches(float spread, float texel) {
#if defined(SUN_TWO)
    return 2;
#elif defined(SUN_MIXED)
    // Up to the smallest stride the fetches only soften the edge; beyond, they
    // average the pixel.
    return spread <= k_sun_min_stride * texel ? 2 : 4;
#else
    return 4;
#endif
}

vec2 sun_position(int level, vec3 rel) {
    return vec2(dot(sun_shadow.row_x.xyz, rel), dot(sun_shadow.row_y.xyz, rel)) +
           sun_shadow.level[level].xy;
}

float sun_level_visibility(int level, vec3 rel, vec2 shift, vec2 axis, float spread, float depth) {
    float texel = sun_shadow.level[level].z;
    float width = sun_shadow.level[level].w;
    vec2 p = sun_position(level, rel) + shift * (VIPER_SUN_NORMAL_TEXELS * texel);
    int fetches = sun_fetches(spread, texel);
    // Fewer fetches lie further apart: the length they cover stays the same.
    float stride = max(spread, k_sun_min_stride * texel) * (4.0 / float(fetches));
    float sum = 0.0;
    for (int k = 0; k < fetches; ++k) {
        float along = (float(k) - 0.5 * (float(fetches) - 1.0)) * stride;
        float across = ((k & 1) == 0 ? 0.25 : -0.25) * texel;
        vec2 uv = (p + axis * along + vec2(-axis.y, axis.x) * across) / width + 0.5;
        // The maps have one mip; naming it takes no derivative inside a branch.
        sum += textureLod(sun_maps, vec4(uv, float(level), depth), 0.0);
    }
    return sum / float(fetches);
}

// 1 lit .. 0 shadowed. rel: ECEF metres from the view's reference eye; drx,
// dry: its screen derivatives, taken before any branch; n: the surface normal.
float sun_visibility(vec3 rel, vec3 drx, vec3 dry, vec3 n) {
    if (dot(n, frame.sun_dir.xyz) <= 0.0) {
        return 1.0;
    }
    int first = int(sun_shadow.info.x);
    int count = int(sun_shadow.info.y);
    bool inside = false;
    float by_position = 0.0;
    float fade_out = 0.0;
    for (int i = first; i < count && !inside; ++i) {
        vec2 p = abs(sun_position(i, rel));
        float reach = max(p.x, p.y) / (sun_shadow.level[i].w * VIPER_SUN_USABLE_SHARE);
        if (reach < 1.0) {
            inside = true;
            bool last = i == count - 1;
            fade_out = last ? sun_ramp(reach, VIPER_SUN_BLEND_SHARE) : 0.0;
            by_position = float(i) + (last ? 0.0 : sun_ramp(reach, k_sun_blend_share));
        }
    }
    if (!inside) {
        return 1.0;
    }
    // The pixel's footprint in the map: an ellipse with these two axes.
    vec2 du = vec2(dot(sun_shadow.row_x.xyz, drx), dot(sun_shadow.row_y.xyz, drx));
    vec2 dv = vec2(dot(sun_shadow.row_x.xyz, dry), dot(sun_shadow.row_y.xyz, dry));
    float m11 = du.x * du.x + dv.x * dv.x;
    float m22 = du.y * du.y + dv.y * dv.y;
    float m12 = du.x * du.y + dv.x * dv.y;
    float a = m11 + m22;
    float det = du.x * dv.y - du.y * dv.x;
    float long2 = 0.5 * (a + sqrt(max(a * a - 4.0 * det * det, 0.0)));
    float long_axis = sqrt(long2);
    float short_axis = abs(det) / max(long_axis, 1e-6);
    vec2 axis = vec2(long2 - m22, m12);
    vec2 other = vec2(m12, long2 - m11);
    if (dot(other, other) > dot(axis, axis)) {
        axis = other;
    }
    axis = dot(axis, axis) > 0.0 ? normalize(axis) : vec2(1.0, 0.0);
    float spread = 0.25 * long_axis;
    float by_size = log2(max(max(short_axis, spread), 1e-6) / sun_shadow.level[0].z);
    float whole = floor(by_size);
    float level = min(max(by_position, whole + sun_ramp(by_size - whole, k_sun_blend_share)),
                      float(count - 1));
    int i = int(level);
    float blend = level - floor(level);

    // Ground below every caster is below depth 0, which only D16 clamps by itself.
    float depth =
        max(dot(sun_shadow.row_z.xyz, rel) + sun_shadow.row_z.w + sun_shadow.east.w, 0.0);
    vec2 shift = vec2(dot(sun_shadow.east.xyz, n), dot(sun_shadow.north.xyz, n));
    float v = sun_level_visibility(i, rel, shift, axis, spread, depth);
    if (blend > 0.0) {
        v = mix(v, sun_level_visibility(i + 1, rel, shift, axis, spread, depth), blend);
    }
    v = mix(v, 1.0, fade_out);
    return mix(1.0, v, sun_shadow.info.z);
}

#endif
