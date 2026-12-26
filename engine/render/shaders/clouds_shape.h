// The cloud layer's shape, shared by the cloud shaders and the unit tests, which run these
// functions on the CPU: where a ray is inside the layer, where that is in the cloud field
// (clouds_field.hpp), and how dense the cloud is there. No textures or uniforms here: the includer
// defines the reads.
#ifndef VIPER_CLOUDS_SHAPE_H
#define VIPER_CLOUDS_SHAPE_H

#include "shared.h"

#ifdef __cplusplus
#include <algorithm>
#include <cmath>

namespace viper::render::gpu {
#define VIPER_INLINE inline
#define VIPER_CONST inline constexpr
using vec3 = float3;
using std::clamp;
using std::exp;
using std::exp2;
using std::floor;
using std::log2;
using std::max;
using std::min;
using std::pow;
using std::sqrt;
inline float mix(float a, float b, float t) {
    return a + (b - a) * t;
}
inline float smoothstep(float edge0, float edge1, float x) {
    const float t = clamp((x - edge0) / (edge1 - edge0), 0.0f, 1.0f);
    return t * t * (3.0f - 2.0f * t);
}
#else
#define VIPER_INLINE
#define VIPER_CONST const
#endif

// --- The includer's reads, at metres in the field (x east, y north, z above the ellipsoid) --
// Metres from the surface of the stored shape, positive inside. It knows no base: under it the
// heaps go on.
float cloud_shape(vec3 at);
// The map (clouds_field.hpp): x how far the surface is drawn in, y growing (1) or dissolving (0).
vec4 cloud_map(vec3 at);
// How far it is to the next cloud: one slice of clouds_field.hpp's Map::lanes, 0..1.
float cloud_lane_read(vec3 at, float slice);
// The detail noise at `at` in repeats: x billows, y wisps.
vec2 cloud_detail(vec3 at, float lod);
// Round heads side by side, all about as large: 1 on top of one, less towards the seams between
// them.
float cloud_heads(vec3 at, float lod);

// --- The layer ------------------------------------------------------------------------------
// Roots of t^2 + 2 b t + c = 0 without cancelling: x = near, y = far.
VIPER_INLINE vec2 stable_roots(float b, float c, float s) {
    float q = -(b + (b >= 0.0f ? s : -s));  // the larger root in magnitude
    float r = q != 0.0f ? c / q : q;
    vec2 roots = {min(q, r), max(q, r)};
    return roots;
}

// Where a ray from the eye (height h_eye, up-cosine mu) is first inside the shell between the
// heights base and top around a planet of radius planet_m: x = in, y = out, metres along the ray.
// Never inside: y <= x.
// Only the first piece. A ray from inside or above that leaves through the base and rises into
// the shell again beyond the horizon has a second one, which is not marched: its far clouds are
// missing. From just above the base that piece can start within the march's range.
VIPER_INLINE vec2 shell_first_piece(float planet_m, float h_eye, float mu, float base, float top) {
    vec2 none = {0.0f, 0.0f};
    float centre = planet_m + h_eye;
    float b = centre * mu;
    // |eye|^2 - (planet + height)^2 as a product: no cancellation between two numbers of 4e13.
    float c_top = (h_eye - top) * (centre + planet_m + top);
    float disc_top = b * b - c_top;
    if (disc_top < 0.0f) {
        return none;
    }
    vec2 at_top = stable_roots(b, c_top, sqrt(disc_top));
    vec2 piece = {max(at_top.x, 0.0f), at_top.y};
    if (piece.y <= 0.0f) {
        return none;
    }
    float c_base = (h_eye - base) * (centre + planet_m + base);
    float disc_base = b * b - c_base;
    if (disc_base >= 0.0f) {
        vec2 at_base = stable_roots(b, c_base, sqrt(disc_base));
        if (at_base.x > piece.x) {
            piece.y = min(at_base.x, piece.y);  // down to the base
        } else {
            piece.x = max(at_base.y, piece.x);  // from under the base: in where the ray leaves it
        }
    }
    return piece;
}

// The density may reach this far below the base, and above the layer's thickness.
VIPER_CONST float CLOUD_BELOW_M = 60.0f;
VIPER_CONST float CLOUD_ABOVE_M = 120.0f;

// --- A ray in the field ---------------------------------------------------------------------
// The field is flat and the earth is not. A point of the world is brought straight down to the
// ellipsoid and from there onto the plane that touches it at the field's anchor (clouds.hpp): x
// east and y north on that plane, and its height stays its height. So every point of the world has
// one place in the field, whatever eye looks at it, clouds stand upright everywhere, and they are
// only squeezed, by 0.3 % at 500 km from the anchor.
struct CloudRay {
    vec3 eye;      // the eye in the field, x and y less a whole number of repeats
    vec2 offset;   // the eye from the axis through the anchor, east and north (m)
    vec2 along;    // how far a metre along the ray goes east and north on the plane
    float climb;   // the ray's up-cosine at the eye
    float centre;  // the eye from the planet's middle (m)
    float spread;  // width of a march pixel at 1 m
};

VIPER_INLINE vec3 cloud_ray_at(CloudRay ray, float t) {
    float more = t * (2.0f * ray.centre * ray.climb + t);
    float radius = sqrt(ray.centre * ray.centre + more);
    float height = ray.eye.z + more / (radius + ray.centre);
    float down = height / radius;
    vec2 gone = {t * ray.along.x, t * ray.along.y};
    vec3 at = {ray.eye.x + gone.x - down * (ray.offset.x + gone.x),
               ray.eye.y + gone.y - down * (ray.offset.y + gone.y), height};
    return at;
}

// --- Density --------------------------------------------------------------------------------
// Repeats of the detail. The two along the ground divide VIPER_CLOUDS_MAP_M, the fine one after its
// turn, or the detail would jump where the field repeats. The noise has lobes of a quarter, a ninth
// and a nineteenth of a repeat: the largest fine ones are as large as the smallest coarse ones, so
// that heads have lobes of every size from 370 m to 17 m.
VIPER_CONST float CLOUD_COARSE_M = VIPER_CLOUDS_MAP_M / 34.0f;
VIPER_CONST float CLOUD_FINE_M = VIPER_CLOUDS_MAP_M / 150.0f;
VIPER_CONST float CLOUD_CLOSE_M = VIPER_CLOUDS_MAP_M / 1825.0f;
// Shifts of the first two. Any will do; these make the cloud over the anchor a fine one.
VIPER_CONST vec3 CLOUD_COARSE_SHIFT = {0.9567f, 0.9807f, 0.9877f};
VIPER_CONST vec3 CLOUD_FINE_SHIFT = {0.7904f, 0.0477f, 0.9443f};
// How far they move the surface; the finer two further on the heads.
VIPER_CONST float CLOUD_COARSE_SWING = 170.0f;
VIPER_CONST float CLOUD_FINE_SWING = 32.0f;
VIPER_CONST float CLOUD_HEAD_FINE_SWING = 67.0f;
VIPER_CONST float CLOUD_CLOSE_SWING = 7.7f;
VIPER_CONST float CLOUD_HEAD_CLOSE_SWING = 18.0f;
// The close one is gone where a sample stands for this many metres, and whole at half of it.
VIPER_CONST float CLOUD_CLOSE_GONE_M = 7.0f;
// The row of smaller ones: how often the largest repeats over the map, how far it moves the
// The heads: how wide the largest are, each next size over the last, how high they stand over their
// width.
VIPER_CONST float CLOUD_HEAD_LARGEST_M = 320.0f;
VIPER_CONST float CLOUD_HEAD_NEXT = 0.42f;
VIPER_CONST float CLOUD_HEAD_HEIGHT = 0.55f;
VIPER_CONST float CLOUD_HEADS_MEAN = 0.62f;
VIPER_CONST vec2 CLOUD_DETAIL_MEAN = {0.63f, 0.67f};

VIPER_CONST float CLOUD_EXTINCTION = 0.07f;  // of density 1, per metre
VIPER_CONST float CLOUD_EDGE_M = 3.0f;       // from no density to that of the skin
// The skin: thin at the surface, dense only this deep. It lets the low sun glow through the rims.
// The heads of growing clouds have a denser and thinner one: they look firm.
VIPER_CONST float CLOUD_SKIN = 0.35f;
VIPER_CONST float CLOUD_SKIN_M = 70.0f;
// A point this deep in the shape without its lobes is in a hollow, one as far outside on a crest.
VIPER_CONST float CLOUD_HOLLOW_M = 160.0f;
VIPER_CONST float CLOUD_HEAD_SKIN = 0.85f;
VIPER_CONST float CLOUD_HEAD_SKIN_M = 25.0f;
// Above the base there is no head up to the first height, and nothing else from the second on.
VIPER_CONST float CLOUD_HEAD_FROM_M = 80.0f;
VIPER_CONST float CLOUD_HEAD_FULL_M = 380.0f;
// The rim: the lowest part of a cloud is thin at its sides and solid this deep. How ragged it is.
VIPER_CONST float CLOUD_THREAD_M = VIPER_CLOUDS_MAP_M / 400.0f;
VIPER_CONST float CLOUD_THREAD_SWING = 90.0f;
// The underside: how often its lumps repeat, how high it rises at the sides, over what depth into
// the cloud, and between its lumps.
VIPER_CONST float CLOUD_BELLY_M = VIPER_CLOUDS_MAP_M / 28.0f;
VIPER_CONST float CLOUD_BELLY_RISE_M = 190.0f;
VIPER_CONST float CLOUD_BELLY_RIM_M = 240.0f;
VIPER_CONST float CLOUD_BELLY_LUMP_M = 150.0f;
VIPER_CONST float CLOUD_BELLY_HIGHEST_M = 620.0f;  // above this none of it matters
// Up to this height above the base the air is on its way to being cloud.
VIPER_CONST float CLOUD_FUZZ_M = 170.0f;
VIPER_CONST float CLOUD_FOOT_M = 85.0f;
VIPER_CONST float CLOUD_LIFT_M = 600.0f;  // the most a base is above that of the layer
// How far in from the side the base frays, up to which heights whole and at all, and how much.
VIPER_CONST float CLOUD_FRAY_M = 420.0f;
VIPER_CONST float CLOUD_FRAY_LOW_M = 50.0f;
VIPER_CONST float CLOUD_FRAY_HIGH_M = 210.0f;
VIPER_CONST float CLOUD_FRAY = 0.85f;
VIPER_CONST float CLOUD_RIM_M = 225.0f;
VIPER_CONST float CLOUD_RIM_RAGGED_M = 450.0f;
VIPER_CONST float CLOUD_BASE_ROUGH_M = 90.0f;  // how uneven the height of the base is

// What is read of the detail.
VIPER_CONST int CLOUD_DETAIL_COARSE = 1;
VIPER_CONST int CLOUD_DETAIL_FINE = 2;
VIPER_CONST int CLOUD_DETAIL_CLOSE = 3;
VIPER_CONST int CLOUD_DETAIL_ALL = 4;  // instead of the close one a row of ever smaller lobes

struct CloudPoint {
    float density;  // 0..1
    float inside;   // metres into the cloud, about, from where its density begins; below 0 outside
    float clear;    // metres without cloud all around, 0 if not known
    float crease;   // 0 between two lobes .. 1 on top of one
};

VIPER_INLINE float cloud_lod(float footprint, float repeat_m) {
    return log2(max(footprint * float(VIPER_CLOUDS_DETAIL_SIZE) / repeat_m, 1e-3f));
}

// How far before the surface the density of an edge this wide begins: as much cloud is gained
// outside as is lost inside, so that clouds keep their size when their edges are widened.
VIPER_INLINE float cloud_edge_begins(float edge) {
    return 0.2f * edge;
}

// Share of the density that is left `side` metres into a cloud from its side.
VIPER_INLINE float cloud_rim(float side, float above) {
    float low = 1.0f - smoothstep(0.0f, 350.0f, above);
    return mix(1.0f, pow(smoothstep(0.0f, CLOUD_RIM_M, side), 1.5f), low);
}

// At `at`, where the map says `map`. `footprint`: how many metres the sample stands for, across the
// ray or along it. `soft`: the edge is at least this wide (m). `base`: height of the layer's base.
// --- The foot -------------------------------------------------------------------------------
// What the clouds stand in: it leans on their sides, sinks away from them, and ends about 1 km out
// as a thin ragged layer at the height of their bases.
VIPER_CONST float FOOT_HIGH_M = 480.0f;  // at the side of a cloud, above the base
VIPER_CONST float FOOT_FLAT_M = 120.0f;  // far from it: rays step over anything much thinner
VIPER_CONST float FOOT_DENSITY = 0.12f;
VIPER_CONST float FOOT_BEGINS = 0.08f;                  // of its nearness to a cloud, 0..1
VIPER_CONST float FOOT_M = VIPER_CLOUDS_MAP_M / 30.0f;  // its rags repeat

struct CloudFoot {
    float density;
    float inside;  // as CloudPoint
    float clear;
};

VIPER_INLINE CloudFoot cloud_foot(vec3 at, float near, float above, float footprint) {
    CloudFoot foot = {0.0f, -1000.0f, 1000.0f};
    if (above > 1.4f * FOOT_HIGH_M + 1000.0f || above < -CLOUD_BELOW_M) {
        return foot;
    }
    float beside = clamp(2.0f * near, 0.0f, 1.0f);
    if (beside <= FOOT_BEGINS) {
        return foot;
    }
    // Up the side of the cloud, flat far from it, and under the cloud only what softens its base.
    float slope = beside * beside * beside * (1.0f - 0.85f * smoothstep(0.55f, 0.85f, near));
    float top = mix(FOOT_FLAT_M, FOOT_HIGH_M, slope);
    // Its top is up to this steep.
    float over = 0.45f * (above - 1.3f * top - 20.0f);
    if (over > 0.0f) {
        foot.clear = over;
        foot.inside = -over;
        return foot;
    }
    float per_m = 1.0f / FOOT_M;
    vec3 q = {(0.8f * at.x + 0.6f * at.y) * per_m, (0.8f * at.y - 0.6f * at.x) * per_m,
              at.z * per_m};
    vec2 broad = cloud_detail(q, max(cloud_lod(footprint, FOOT_M), 0.5f));
    q = q * 4.0f;
    q.z += 0.37f;
    vec2 fine = cloud_detail(q, cloud_lod(footprint, 0.25f * FOOT_M));
    float ragged = 1.3f * (broad.x - CLOUD_DETAIL_MEAN.x) + 1.0f * (broad.y - CLOUD_DETAIL_MEAN.y) +
                   0.5f * (fine.x - CLOUD_DETAIL_MEAN.x) + 0.6f * (fine.y - CLOUD_DETAIL_MEAN.y);
    float thick = smoothstep(FOOT_BEGINS, 1.0f, beside + ragged - 0.12f) *
                  smoothstep(FOOT_BEGINS, 0.25f, beside);
    // It ends by growing thin like smoke, not flat like paper.
    top *= clamp(0.85f + 0.5f * ragged, 0.65f, 1.3f);
    foot.clear = 0.0f;
    foot.inside = min(0.6f * (top - above), above + 20.0f);
    float edge = max(0.4f * top, max(footprint, 12.0f));
    foot.density = FOOT_DENSITY * thick * smoothstep(0.0f, edge, foot.inside);
    if (foot.density <= 0.0f) {
        foot.inside = min(foot.inside, -1.0f);
    }
    return foot;
}

// The cloud itself, without its foot.
VIPER_INLINE CloudPoint cloud_body(vec3 at, vec4 map, float base, float footprint, float soft,
                                   int detail) {
    // Each cloud has a base of its own, up to CLOUD_LIFT_M above that of the layer.
    float above = at.z - base - CLOUD_LIFT_M * map.w;
    float side = cloud_shape(at);
    float begins = cloud_edge_begins(soft);
    float clear = max(-min(side, above) - VIPER_CLOUDS_CLEAR_M - begins, 0.0f);
    side -= 2.0f * VIPER_CLOUDS_SHAPE_SPAN_M * map.x;
    float rough = side;
    // Where a cloud is left out its shape is far outside, but another cloud may be near: what is
    // sure is `clear`.
    CloudPoint none = {0.0f, min(-clear, -1.0f), clear, 1.0f};
    if (min(side, above) + VIPER_CLOUDS_SWING_M + begins <= 0.0f || above < -CLOUD_BELOW_M) {
        return none;
    }
    float solid = map.y;
    // The underside is no plate: it rises towards the sides and hangs in broad lumps. `up`: above
    // it.
    float up = above;
    float lump = 0.5f;
    if (above < CLOUD_BELLY_HIGHEST_M) {
        vec3 under = {at.x * (1.0f / CLOUD_BELLY_M), at.y * (1.0f / CLOUD_BELLY_M), 0.37f};
        lump = clamp(
            0.5f + 1.7f * (cloud_detail(under, max(cloud_lod(footprint, CLOUD_BELLY_M), 1.0f)).x -
                           CLOUD_DETAIL_MEAN.x),
            0.0f, 1.0f);
        up -= CLOUD_BELLY_RISE_M * (1.0f - smoothstep(-60.0f, CLOUD_BELLY_RIM_M, rough)) +
              CLOUD_BELLY_LUMP_M * (1.0f - lump);
    }
    float head =
        smoothstep(CLOUD_HEAD_FROM_M, CLOUD_HEAD_FULL_M, up) * smoothstep(0.35f, 0.8f, solid);
    // Air that sinks beside a cloud spreads at its base, as on a plate of glass: a thin foot...
    side += CLOUD_FOOT_M * solid * clamp(2.0f * map.z, 0.0f, 1.0f) *
            (1.0f - smoothstep(20.0f, CLOUD_FRAY_HIGH_M, up));
    // ...that frays to the sides as if it dissolved there.
    float fray = (1.0f - smoothstep(CLOUD_FRAY_LOW_M, CLOUD_FRAY_HIGH_M, up)) *
                 (1.0f - smoothstep(-0.2f * CLOUD_FRAY_M, CLOUD_FRAY_M, side));
    solid *= 1.0f - CLOUD_FRAY * fray;
    // The base is smoother than the heads.
    float calm = mix(0.75f, 1.0f, smoothstep(0.0f, 260.0f, up));
    vec3 q = at * (1.0f / CLOUD_COARSE_M) + CLOUD_COARSE_SHIFT;
    vec2 a = cloud_detail(q, cloud_lod(footprint, CLOUD_COARSE_M));
    a.x -= CLOUD_DETAIL_MEAN.x;
    a.y -= CLOUD_DETAIL_MEAN.y;
    float d = side + calm * CLOUD_COARSE_SWING * mix(2.6f * a.y - 0.16f, 0.6f * a.x, solid);
    // Growing heads get domes; thin, low and dissolving edges get threads.
    float wisp = clamp(1.0f - solid + 0.75f * (1.0f - smoothstep(0.0f, 220.0f, up)) +
                           0.5f * (1.0f - smoothstep(-0.17f, 0.08f, a.y)),
                       0.0f, 1.0f);
    float fine = 0.0f;
    float fine_lod = cloud_lod(footprint, CLOUD_FINE_M);
    // Not deep inside, where it hardly shows, nor where it is blurred to its mean.
    float fine_share =
        (1.0f - smoothstep(40.0f, 80.0f, d)) * (1.0f - smoothstep(3.5f, 5.0f, fine_lod));
    float fine_swing = CLOUD_FINE_SWING * mix(0.35f, 1.6f, wisp);
    if (detail >= CLOUD_DETAIL_FINE && fine_share > 0.0f && d > -fine_swing) {
        // Turned against the coarse one, so that the two grids never line up.
        q.x = (0.8f * at.x + 0.6f * at.y) * (1.0f / CLOUD_FINE_M);
        q.y = (0.8f * at.y - 0.6f * at.x) * (1.0f / CLOUD_FINE_M);
        q.z = at.z * (1.0f / CLOUD_FINE_M);
        vec2 b = cloud_detail(q + CLOUD_FINE_SHIFT, fine_lod);
        b.x -= CLOUD_DETAIL_MEAN.x;
        b.y -= CLOUD_DETAIL_MEAN.y;
        fine = b.x * fine_share;
        d += mix(0.55f, 1.0f, calm) * fine_swing * fine_share *
             clamp(1.0f + 5.0f * a.y, 0.35f, 1.7f) * mix(b.x, 2.2f * b.y, wisp) *
             mix(1.8f, 1.0f, solid);
    }
    float torn = max(fray, 1.0f - map.y);  // the heads get none
    float low = 1.0f - smoothstep(0.5f * CLOUD_FUZZ_M, 1.5f * CLOUD_FUZZ_M, up);
    float thread = 0.0f;
    if (detail >= CLOUD_DETAIL_FINE && max(torn, low) > 0.0f && d > -CLOUD_THREAD_SWING) {
        // Finer threads, lying flat.
        q.x = (0.6f * at.x - 0.8f * at.y) * (1.0f / CLOUD_THREAD_M);
        q.y = (0.6f * at.y + 0.8f * at.x) * (1.0f / CLOUD_THREAD_M);
        q.z = at.z * (2.5f / CLOUD_THREAD_M);
        float lod = cloud_lod(footprint, CLOUD_THREAD_M);
        thread =
            (cloud_detail(q, lod).y - CLOUD_DETAIL_MEAN.y) * (1.0f - smoothstep(3.5f, 5.0f, lod));
        d += CLOUD_THREAD_SWING * torn * 2.2f * thread * (1.0f - smoothstep(60.0f, 120.0f, d));
    }
    // Heads upon heads: each size sits on the surface the larger one made.
    float seams = 0.0f;
    float size = CLOUD_HEAD_LARGEST_M;
    float weight = 0.45f;
    float firm = 1.0f - wisp;
    // Calm places beside finely built ones.
    float rough_here = mix(0.4f, 1.1f, smoothstep(-0.12f, 0.12f, a.y));
    for (int i = 0; i < detail && firm > 0.0f; ++i) {
        float swing = CLOUD_HEAD_HEIGHT * size * firm * (i > 0 ? rough_here : 1.0f);
        float repeat = size * float(VIPER_CLOUDS_DETAIL_HEADS);
        // As many as fit into the map, and each size turned against the last.
        repeat = VIPER_CLOUDS_MAP_M / (5.0f * floor(VIPER_CLOUDS_MAP_M / (5.0f * repeat) + 0.5f));
        float lod = cloud_lod(0.6f * footprint, repeat);
        float share = 1.0f - smoothstep(2.5f, 4.0f, lod);
        if (share <= 0.0f || d < -swing || d > 80.0f) {
            break;
        }
        if (i % 2 == 0) {
            q.x = at.x;
            q.y = 0.8f * at.y + 0.6f * at.z;
            q.z = 0.8f * at.z - 0.6f * at.y;
        } else {
            q.x = 0.6f * at.x - 0.8f * at.z;
            q.y = at.y;
            q.z = 0.6f * at.z + 0.8f * at.x;
        }
        float dome = cloud_heads(q * (1.0f / repeat) + CLOUD_FINE_SHIFT, lod) - CLOUD_HEADS_MEAN;
        d += share * swing * dome;
        seams += share * weight * dome;
        weight *= 0.75f;
        size *= CLOUD_HEAD_NEXT;
    }
    // Never out of what the map and the shape call empty, where the cloud would end in a wall.
    side = min(d, rough + VIPER_CLOUDS_SWING_M - 10.0f);
    // One height at which the air begins to condense: nothing hangs below the base.
    float over_base = up + CLOUD_BASE_ROUGH_M * a.y + CLOUD_FUZZ_M * low * thread;
    d = min(side, over_base + 10.0f);
    // No edge sharper than what the sample stands for.
    float edge = max(CLOUD_EDGE_M * mix(1.0f, 10.0f, wisp), max(footprint, soft));
    float begun = (d + cloud_edge_begins(edge)) / edge;
    CloudPoint cloud = {0.0f, begun * edge, clear, 1.0f};
    if (begun > 0.0f) {
        // Low down the skin is at the sides only, or the middle of the base would be thin.
        float deep = mix(side, d, smoothstep(0.0f, 250.0f, up));
        cloud.density = smoothstep(0.0f, 1.0f, begun) * mix(0.10f, 1.0f, solid * solid) *
                        mix(0.55f, 1.0f, smoothstep(0.0f, 500.0f, up)) *
                        mix(0.004f, 1.0f, pow(smoothstep(-40.0f, CLOUD_FUZZ_M, over_base), 2.0f)) *
                        mix(mix(CLOUD_SKIN, CLOUD_HEAD_SKIN, head), 1.0f,
                            smoothstep(0.0f, mix(CLOUD_SKIN_M, CLOUD_HEAD_SKIN_M, head), deep)) *
                        cloud_rim(side + CLOUD_RIM_RAGGED_M * (a.y + 0.4f * fine), up);
        float lobes = 1.1f * a.x + 0.6f * fine + 2.2f * seams + 1.6f * low * (lump - 0.5f);
        float crest = 1.0f - smoothstep(-CLOUD_HOLLOW_M, CLOUD_HOLLOW_M,
                                        min(rough, 12.0f + 0.5f * over_base));
        // Light gets through a cloud that dissolves: it has no dark hollows.
        cloud.crease =
            clamp(mix(0.75f, crest, smoothstep(0.3f, 0.8f, solid)) + 0.35f * lobes, 0.0f, 1.0f);
    }
    return cloud;
}

VIPER_INLINE CloudPoint cloud_point(vec3 at, vec4 map, float base, float footprint, float soft,
                                    int detail) {
    CloudPoint cloud = cloud_body(at, map, base, footprint, soft, detail);
    CloudFoot foot = cloud_foot(at, map.z, at.z - base, footprint);
    cloud.clear = min(cloud.clear, foot.clear);
    if (foot.density > cloud.density) {
        cloud.crease = 0.55f;
    }
    cloud.density = max(cloud.density, foot.density);
    cloud.inside = max(cloud.inside, foot.inside);
    return cloud;
}

// Extinction per metre for light that crosses whole clouds: the shape without its detail.
VIPER_INLINE float cloud_smooth_extinction(vec3 at, float base) {
    if (at.z < base) {
        return 0.0f;
    }
    vec4 map = cloud_map(at);
    float above = at.z - base - CLOUD_LIFT_M * map.w;
    if (above < 0.0f) {
        return 0.0f;
    }
    float side = cloud_shape(at) - 2.0f * VIPER_CLOUDS_SHAPE_SPAN_M * map.x;
    return CLOUD_EXTINCTION * 0.9f * smoothstep(-30.0f, 50.0f, min(side, above)) *
           mix(0.25f, 1.0f, map.y) * cloud_rim(side, above);
}

// --- Free lanes ------------------------------------------------------------------------------
// Which eighth of the compass a direction on the ground is in: 0 from east to north-east, then on
// towards north.
VIPER_INLINE float cloud_eighth(vec2 along) {
    float x = max(along.x, -along.x);
    float y = max(along.y, -along.y);
    if (along.y >= 0.0f) {
        return along.x >= 0.0f ? (y <= x ? 0.0f : 1.0f) : (y > x ? 2.0f : 3.0f);
    }
    return along.x < 0.0f ? (y <= x ? 4.0f : 5.0f) : (y > x ? 6.0f : 7.0f);
}

// Height of the slices of Map::lanes above the base.
VIPER_INLINE float cloud_lane_height(float layer, float thickness) {
    return layer * (thickness + VIPER_CLOUDS_SWING_M) / float(VIPER_CLOUDS_LANE_LAYERS);
}

// How far a ray in this eighth goes on from `at`, in metres along it, before it can meet a cloud.
// A slice knows the clouds that reach above its height, whatever is below: a ray over the low ones
// sees far. One that comes down leaves its slice, and must look again there. `level`: metres on the
// ground per metre along the ray.
VIPER_INLINE float cloud_lane(vec3 at, float base, float thickness, float eighth, float climb,
                              float level) {
    float above = at.z - base;
    // Not the slice right under the ray, or one that comes down would hardly get on.
    float layer = clamp(floor(above / cloud_lane_height(1.0f, thickness) - 0.3f), 0.0f,
                        float(VIPER_CLOUDS_LANE_LAYERS - 1));
    float lane = cloud_lane_read(at, layer * float(VIPER_CLOUDS_LANE_EIGHTHS) + eighth) *
                 VIPER_CLOUDS_LANE_REACH_M / level;
    if (layer > 0.0f && climb < 0.0f) {
        lane = min(lane, (above - cloud_lane_height(layer, thickness)) / -climb);
    }
    return lane;
}

#ifdef __cplusplus
}  // namespace viper::render::gpu
#endif

#endif
