// The clouds feature's shared shader code (features::kClouds, DR-56): the
// world-anchored dither and noise coordinates, density and lighting.
// include/viper/render/clouds.hpp has the same dither and noise coordinates in
// C++ (the unit tests pin that side down); keep them together. The layer's
// shell and density are in clouds_shape.h, the light in a cloud and the march
// in clouds_ray.h; the tests run those themselves.
//
// One layer between two heights above the ellipsoid, a shell around the
// planet sphere the atmosphere uses. Lengths in metres here (the atmosphere's
// are km). Positions are camera-relative ECEF (rel), as in every scene shader.
#ifndef VIPER_CLOUDS_GLSL
#define VIPER_CLOUDS_GLSL

#include "atmosphere.glsl"
#include "clouds_shape.h"

layout(push_constant) uniform PushBlock {
    CloudsPush pc;
};

const float NOISE_TILE_M = 12000.0;  // clouds::kNoiseTileM
const float MAX_RANGE_M = 100000.0;  // clouds::kMaxRangeM
const float NO_SURFACE = 1.0e7;      // distance stored where the scene target has no depth

// Height above the ellipsoid of the point `rel` metres from the eye.
float height_at(ViewData v, vec3 rel) {
    float centre = bottom_radius() * 1000.0 + v.eye_up.w;
    vec3 p = v.eye_up.xyz * centre + rel;
    return v.eye_up.w + (2.0 * centre * dot(rel, v.eye_up.xyz) + dot(rel, rel)) / (length(p) + centre);
}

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

// --- The world-anchored dither: clouds::dither_at, bit for bit --------------------------------
uvec3 pcg3d(uvec3 v) {
    v = v * 1664525u + 1013904223u;
    v.x += v.y * v.z;
    v.y += v.z * v.x;
    v.z += v.x * v.y;
    v ^= v >> 16u;
    v.x += v.y * v.z;
    v.y += v.z * v.x;
    v.z += v.x * v.y;
    return v;
}

// The hash of a cell, 0..1.
float hash_unit(uvec3 cell) {
    return float(pcg3d(cell).x >> 8u) * (1.0 / 16777216.0);
}

// `rel`: a sample's camera-relative position; `distance`: how far it is; `pixel_angle`: the
// tangent one march pixel covers. Cells are about a pixel wide there, 1 m to 256 m.
float world_dither(ViewData v, vec3 rel, float distance, float pixel_angle) {
    int shift = findMSB(uint(clamp(distance * pixel_angle, 1.0, 256.0)));
    ivec3 world = ivec3(v.eye_x, v.eye_y, v.eye_z) + ivec3(floor(v.eye_rem.xyz + rel));
    return hash_unit(uvec3(world >> shift));
}

// --- Density ----------------------------------------------------------------------------------
layout(set = 1, binding = 1) uniform sampler3D noise_volume;  // clouds.hpp bake_noise, repeating

// clouds::noise_origin: this eye in noise tiles, a whole number of eight-tile
// periods (96 km) removed. Any whole number keeps the lookups anchored, so the
// rounding of the float division does not matter.
vec3 noise_origin(ViewData v) {
    const int wrap = int(8.0 * NOISE_TILE_M);
    ivec3 m = ivec3(v.eye_x, v.eye_y, v.eye_z);
    m -= wrap * ivec3(floor(vec3(m) / float(wrap)));
    return (vec3(m) + v.eye_rem.xyz) / NOISE_TILE_M;
}

vec3 eye_noise;  // noise_origin of the eye being marched, set before cloud_density

vec4 cloud_noise(vec3 q) {
    return textureLod(noise_volume, q, 0.0);
}

// Signed density (clouds_shape.h) at `rel`, `h` metres above the ellipsoid.
float cloud_density(vec3 rel, float h) {
    vec3 q = eye_noise + rel / NOISE_TILE_M;
    float body = cloud_body(q, (h - pc.layer.x) / pc.layer.y, pc.layer.z);
#ifdef CLOUDS_TARGET
    return cloud_detail(q, body);
#else
    return body;
#endif
}

// The same for the way to the sun, where the detail counts only by its mean.
float cloud_density_smooth(vec3 rel, float h) {
    vec3 q = eye_noise + rel / NOISE_TILE_M;
    float body = cloud_body(q, (h - pc.layer.x) / pc.layer.y, pc.layer.z);
#ifdef CLOUDS_TARGET
    return body - CLOUD_MEAN_BITE;
#else
    return body;
#endif
}

#endif
