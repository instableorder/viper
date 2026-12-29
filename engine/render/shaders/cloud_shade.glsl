// What clouds leave of the light on everything in the scene. The map is made by clouds_shade.comp:
// for a place at the clouds' base, along the way to the sun, what gets through all layers.
#ifndef VIPER_CLOUD_SHADE_GLSL
#define VIPER_CLOUD_SHADE_GLSL

#include "common.glsl"

layout(set = 0, binding = 9) uniform sampler2D cloud_shade_map;

struct CloudShade {
    float sun;     // of the sunlight, straight on
    float spread;  // of the sunlight on level ground, scattered about by the cloud
    float sky;     // of the light from the sky
    float haze;    // of the light on the air in front of it, beyond what the haze volume knows
};

// rel: ECEF metres from the first view's eye.
CloudShade cloud_shade(vec3 rel) {
    if (frame.cloud_east.w <= 0.0) {
        return CloudShade(1.0, 0.0, 1.0, 1.0);
    }
    ViewData v = frame.views[0];
    // As cloud_ray_at.
    float centre = frame.atmo.x * 1e3 + v.eye_up.w;
    float more = 2.0 * centre * dot(rel, v.eye_up.xyz) + dot(rel, rel);
    float radius = sqrt(centre * centre + more);
    float height = v.eye_up.w + more / (radius + centre);
    vec2 gone = vec2(dot(rel, frame.cloud_east.xyz), dot(rel, frame.cloud_north.xyz));
    vec2 eye = vec2(dot(v.eye_up.xyz, frame.cloud_east.xyz), dot(v.eye_up.xyz, frame.cloud_north.xyz)) * centre;
    vec2 at = v.cloud_eye.xy + gone - height / radius * (eye + gone);
    float below = frame.cloud_sun.w - height;
    at += frame.cloud_sun.xy * (below / frame.cloud_sun.z);
    vec3 left = textureLod(cloud_shade_map, at / VIPER_CLOUDS_MAP_M, 0.0).rgb;
    // The map holds for what is below the clouds. Higher up less and less of them is above.
    left = mix(left, vec3(1.0, 0.0, 1.0), smoothstep(0.0, 600.0, -below));
    return CloudShade(left.r, left.g, left.b, max(left.b, min(frame.mist.w, 1.0)));
}

#endif
