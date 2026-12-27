// What the cloud march, its smoothing and the upsample share (features::kClouds, DR-56).
//
// One layer between two heights above the ellipsoid, a shell around the
// planet sphere the atmosphere uses. Lengths in metres here (the atmosphere's
// are km). Positions are camera-relative ECEF (rel), as in every scene shader.
#ifndef VIPER_CLOUDS_GLSL
#define VIPER_CLOUDS_GLSL

#include "atmosphere.glsl"

layout(push_constant) uniform PushBlock {
    CloudsPush pc;
};

#ifdef CLOUD_WEATHER
const float MAX_RANGE_M = 500000.0;  // two closed decks, seen from between them, meet at the horizon
#else
const float MAX_RANGE_M = 100000.0;  // clouds::kMaxRangeM
#endif
const float NO_SURFACE = 1.0e7;      // distance stored where the scene target has no depth

// Ray length per unit of view-axis distance for a pixel, so a depth (distance
// along the view axis) becomes a distance along the ray.
float ray_scale(ViewData v, vec2 ndc) {
    vec4 f = v.fov;
    vec2 xy = vec2(ndc.x * 0.5 * (f.x + f.y) + 0.5 * (f.y - f.x),
                   ndc.y * 0.5 * (f.z + f.w) + 0.5 * (f.w - f.z));
    return length(vec3(xy, 1.0));
}

// Distance along the ray to what the scene target holds there (NO_SURFACE: sky).
float surface_distance(float depth, float scale) {
    return depth > 0.0 ? pc.near_plane / depth * scale : NO_SURFACE;
}

#endif
