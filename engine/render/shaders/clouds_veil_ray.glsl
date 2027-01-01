// One veil of ice (clouds_veils.glsl) along a ray from the eye. Before this is included: VEIL_MAP and VEIL_LIST.
#ifndef VIPER_CLOUDS_VEIL_RAY_GLSL
#define VIPER_CLOUDS_VEIL_RAY_GLSL

#include "atmosphere.glsl"
#include "clouds_ray.h"
#include "clouds_veils.glsl"

CloudRay veil_ray(ViewData v, vec3 dir) {
    CloudRay ray;
    ray.eye = vec3(v.cloud_eye.xy, v.eye_up.w);
    ray.offset = v.cloud_eye.zw;
    ray.along = vec2(dot(dir, frame.cloud_east.xyz), dot(dir, frame.cloud_north.xyz));
    ray.climb = dot(dir, v.eye_up.xyz);
    ray.centre = bottom_radius() * 1000.0 + v.eye_up.w;
    ray.curve = 1.0 / ray.centre;
    return ray;
}

// Veil `i` where the ray `dir` (ECEF) meets it: rgb its light (exposed), a what it leaves of all that is behind it. Only
// if it lies over the eye, or under it: that lies behind all other clouds or in front of them. From inside a veil it is what is
// left of it on the way out. `pixel`: the angle of a pixel; `surface`: what is farther away is hidden (m); `from_sky`
// and `from_ground`: light from there, as clouds_march.vert has it; `t`: how far away it is, 0 if there is none.
vec4 veil_on_ray(int i, bool over, CloudRay ray, ViewData v, vec3 dir, float pixel, float surface, vec3 from_sky,
                 vec3 from_ground, out float t) {
    t = 0.0;
    const vec4 none = vec4(0.0, 0.0, 0.0, 1.0);
    vec4 veil = VEIL_LIST[i];
    float low = veil.x - 0.5 * veil.y;
    float high = veil.x + 0.5 * veil.y;
    // Seen from below there is all of it, also for a ray that goes down at first: that gets
    // there beyond the horizon.
    bool is_over = ray.eye.z < low || ray.climb > 0.0;
    if (veil.z <= 0.0 || is_over != over) {
        return none;
    }
    float from = over ? max(low, ray.eye.z) : low;
    float to = over ? high : min(high, ray.eye.z);
    float part = (to - from) / veil.y;
    float up = 0.5 * (from + to) - ray.eye.z;
    // Where the ray gets there, without small differences of large numbers.
    float a = ray.centre * ray.climb;
    float b = up * (2.0 * ray.centre + up);
    float root = a * a + b;
    if (part <= 0.0 || root <= 0.0) {
        return none;
    }
    float there = over ? (a > 0.0 ? b / (a + sqrt(root)) : sqrt(root) - a) : -b / (sqrt(root) - a);
    const float range = 700000.0;  // as far as it can be from under it
    if (there >= min(surface, range)) {
        return none;
    }
    vec3 at = cloud_ray_at(ray, there);
    vec2 here = veil_here(i, at.xy);
    if (here.x + here.y <= 0.002) {
        return none;
    }
    vec2 place = at.xy / VIPER_CLOUDS_MAP_M;
    float level = abs(ray.climb * ray.centre + there) / (ray.centre + up);
    // A pixel on the veil: as wide as it is there, and longer the flatter one looks along it.
    float wide = there * pixel / VIPER_CLOUDS_MAP_M;
    vec2 ahead = ray.along / max(length(ray.along), 1.0e-4);
    float deep = veil_deep(i, here,
                           textureGrad(VEIL_MAP, vec3(place, float(i)), wide * vec2(-ahead.y, ahead.x),
                                       wide / max(level, 0.05) * ahead)
                               .r);
    if (deep <= 0.0) {
        return none;
    }
    float hidden = (1.0 - exp(-deep * part / max(level, 0.03))) * (1.0 - smoothstep(0.75, 1.0, there / range));
    VeilLight light;
    vec3 p = v.eye_up.xyz * ray.centre + dir * there;
    float r = length(p);
    light.sun = frame.sun_illum.rgb * sun_transmittance(r * 1e-3, dot(p, frame.sun_dir.xyz) / r);
    light.from_sky = from_sky;
    light.from_ground = from_ground;
    light.sun_height = frame.cloud_sun.z;
    light.towards = dot(dir, frame.sun_dir.xyz);
    vec4 haze = aerial_perspective(dir * there);
    vec3 lit = veil_lit(deep, over, light) * haze.a + haze.rgb * frame.sun_illum.rgb;
    t = there;
    return vec4(hidden * lit * exposure.pre_exposure, 1.0 - hidden);
}

#endif
