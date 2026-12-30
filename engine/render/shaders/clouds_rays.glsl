// The ray inspector (src/clouds_rays.hpp): counts what each ray of the cloud march does. Without RAYS all of it is empty.
#ifndef VIPER_CLOUDS_RAYS_GLSL
#define VIPER_CLOUDS_RAYS_GLSL

const int RAY_IN_AIR = 0;    // a look for the next cloud
const int RAY_IN_CLOUD = 1;  // a step through one
const int RAY_LIGHT = 2;     // a look at the light there

#ifdef RAYS
#extension GL_KHR_shader_subgroup_ballot : require
#ifdef FAR_VIEW
#define RAYS_SET 3  // where it writes its images is in 2
#else
#define RAYS_SET 2
#endif
layout(set = RAYS_SET, binding = 0, std430) writeonly buffer RaysBlock {
    uvec2 rays[];  // x: VIPER_RAYS_BITS for each kind of look, y: how often the card did them, in sixteenths
};
layout(set = RAYS_SET, binding = 1, std430) buffer RayTotalsBlock {
    uint totals[];  // VIPER_RAYS_TOTALS for each march
};

uvec3 ray_looks = uvec3(0u);
// The card does the same for a group of rays at once, whether all of them need it or one: of that each has its share.
vec3 ray_runs = vec3(0.0);

void ray_does(int what) {
    ray_looks[what] += 1u;
    ray_runs[what] += 1.0 / float(max(subgroupBallotBitCount(subgroupBallot(true)), 1u));
}

// `march`: which one this is (VIPER_RAYS_*); `layer`: the eye; `here`: the pixel. `covers`: those that this ray stands for, along each axis.
void rays_store(int march, int layer, ivec2 here, ivec2 covers) {
    const uint most = (1u << VIPER_RAYS_BITS) - 1u;
    uvec3 looks = min(ray_looks, uvec3(most));
    float runs = ray_runs.x + ray_runs.y + ray_runs.z;
    uvec2 packed = uvec2(looks.x | looks.y << VIPER_RAYS_BITS | looks.z << (2 * VIPER_RAYS_BITS), uint(16.0 * runs + 0.5));
    ivec2 from = here / covers * covers;
    for (int y = 0; y < covers.y; ++y) {
        for (int x = 0; x < covers.x; ++x) {
            ivec2 p = from + ivec2(x, y);
            if (max(p.x, p.y) < VIPER_RAYS_WIDE) {
                rays[(march + layer) * VIPER_RAYS_WIDE * VIPER_RAYS_WIDE + p.y * VIPER_RAYS_WIDE + p.x] = packed;
            }
        }
    }
    int at = (march == VIPER_RAYS_NEAR ? 0 : march - 1) * VIPER_RAYS_TOTALS;
    atomicAdd(totals[at], 1u);
    atomicMax(totals[at + 8], gl_SubgroupSize);
    uint both = ray_looks.x + ray_looks.y;
    if (both == 0u) {
        return;
    }
    atomicAdd(totals[at + 1], 1u);
    for (int k = 0; k < 3; ++k) {
        atomicAdd(totals[at + 2 + k], ray_looks[k]);
        atomicAdd(totals[at + 5 + k], uint(16.0 * ray_runs[k] + 0.5));
    }
    atomicAdd(totals[at + VIPER_RAYS_BINS_AT + min(int(both) / VIPER_RAYS_BIN, VIPER_RAYS_BINS - 1)], 1u);
}
#else
void ray_does(int what) {}
#endif

#endif
