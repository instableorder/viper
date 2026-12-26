// The clouds feature: where the field lies on the earth (clouds.hpp), and what the shaders compute
// themselves: the layer's shell and density (clouds_shape.h), the light volumes (clouds_light.h),
// the light and the march (clouds_ray.h) and the upsample's weights (clouds_upsample.h). No GPU.
#include "test_harness.hpp"

#include <viper/render/clouds.hpp>
#include <viper/render/clouds_field.hpp>
#include <viper/sim/geo.hpp>

#include <algorithm>
#include <array>
#include <clouds_light.h>
#include <clouds_ray.h>
#include <clouds_upsample.h>
#include <cmath>
#include <cstdint>
#include <functional>
#include <tuple>
#include <utility>
#include <vector>

using namespace viper;
using namespace viper::render::clouds;
namespace gpu = viper::render::gpu;

namespace {

constexpr double kPlanet = 6360000.0;
constexpr double kPi = 3.14159265358979;
constexpr double kRad = kPi / 180.0;
constexpr auto kBaseM = static_cast<double>(kSmallCumulus.base);
constexpr auto kTopM = static_cast<double>(kSmallCumulus.base + kSmallCumulus.thickness);
constexpr float kBase = kSmallCumulus.base;
constexpr float kTop = kSmallCumulus.base + kSmallCumulus.thickness;

struct Interval {
    double enter, exit;
};

bool near(double a, double b, double eps) {
    return std::abs(a - b) <= eps;
}

// Distance to a sphere of `height` above the planet from an eye at `eye_h`,
// along a ray with up-cosine mu: the exact far root, to compare with.
double far_root(double eye_h, double mu, double height) {
    const double c = kPlanet + eye_h;
    const double r = kPlanet + height;
    return -c * mu + std::sqrt(c * c * mu * mu - c * c + r * r);
}

// clouds_shape.h's shell for the layer, in the shader's floats.
Interval shell(double eye_h, double mu) {
    const gpu::vec2 piece =
        gpu::shell_first_piece(static_cast<float>(kPlanet), static_cast<float>(eye_h),
                               static_cast<float>(mu), kBase, kTop);
    return {static_cast<double>(piece.x), static_cast<double>(piece.y)};
}

// Height above the planet at distance t along the ray.
double height_along(double eye_h, double mu, double t) {
    const double c = kPlanet + eye_h;
    return std::sqrt(c * c + 2.0 * c * mu * t + t * t) - kPlanet;
}

// --- What the shaders read, as the GPU's samplers read it -----------------------------------
struct Volume {
    std::vector<std::uint8_t> texels;
    std::array<int, 3> size{};
    int channels = 1;
    bool repeats_up = false;
    std::size_t offset = 0;

    // Linear between texel centres, `at` in 0..1 of the volume.
    [[nodiscard]] float read(gpu::vec3 at, int channel) const {
        const std::array<float, 3> uvw{at.x, at.y, at.z};
        std::array<std::array<int, 2>, 3> cell{};
        std::array<float, 3> part{};
        for (std::size_t a = 0; a < 3; ++a) {
            const float texel = uvw[a] * static_cast<float>(size[a]) - 0.5F;
            const float whole = std::floor(texel);
            part[a] = texel - whole;
            for (int side = 0; side < 2; ++side) {
                const int i = static_cast<int>(whole) + side;
                cell[a][static_cast<std::size_t>(side)] = a == 2 && !repeats_up
                                                              ? std::clamp(i, 0, size[a] - 1)
                                                              : ((i % size[a]) + size[a]) % size[a];
            }
        }
        float sum = 0.0F;
        for (std::size_t corner = 0; corner < 8; ++corner) {
            const std::array<std::size_t, 3> side{corner & 1U, (corner >> 1U) & 1U, corner >> 2U};
            float weight = 1.0F / 255.0F;
            for (std::size_t a = 0; a < 3; ++a) {
                weight *= side[a] == 1 ? part[a] : 1.0F - part[a];
            }
            const int texel =
                (cell[2][side[2]] * size[1] + cell[1][side[1]]) * size[0] + cell[0][side[0]];
            sum +=
                weight * static_cast<float>(
                             texels[offset + static_cast<std::size_t>(texel * channels + channel)]);
        }
        return sum;
    }
};

const CloudField& field() {
    static const CloudField f{kSmallCumulus};
    return f;
}

const Volume& shape_volume() {
    static const Volume v{field().shape(),
                          {VIPER_CLOUDS_SHAPE_SIZE, VIPER_CLOUDS_SHAPE_SIZE,
                           static_cast<int>(field().shape_layers())}};
    return v;
}

const std::array<Volume, VIPER_CLOUDS_DETAIL_LEVELS>& detail_volumes() {
    static const std::array<Volume, VIPER_CLOUDS_DETAIL_LEVELS> levels = [] {
        std::array<Volume, VIPER_CLOUDS_DETAIL_LEVELS> v;
        const std::vector<std::uint8_t> all = bake_detail();
        std::size_t offset = 0;
        for (std::size_t l = 0; l < v.size(); ++l) {
            const int n = VIPER_CLOUDS_DETAIL_SIZE >> l;
            v[l] = {all, {n, n, n}, 4, true, offset};
            offset += static_cast<std::size_t>(n * n * n * 4);
        }
        return v;
    }();
    return levels;
}

// What the reads below find. A test sets what it needs and puts the rest back.
struct Sky {
    explicit Sky(double coverage = kSmallCumulus.coverage) {
        CloudField::Map m = field().map(coverage);
        map = {std::move(m.clouds), {VIPER_CLOUDS_MAP_SIZE, VIPER_CLOUDS_MAP_SIZE, 1}, 4};
        lanes = std::move(m.lanes);
    }
    Volume map;
    std::vector<std::uint8_t> lanes;
    // Instead of the field: metres inside a cloud at a place, all of it growing and smooth.
    std::function<float(gpu::vec3)> made_up;
    gpu::vec3 to_sun{0.0F, 0.6F, 0.8F};
};
Sky& sky() {
    static Sky s;
    return s;
}

const FieldFrame& frame() {
    return field_frame();
}

// A ray as the march shader sets it up, for an eye anywhere.
gpu::CloudRay ray_from(const sim::Vec3& eye, const sim::Vec3& dir) {
    const sim::geo::Geodetic geo = sim::geo::to_geodetic(eye);
    const sim::Vec3 up = -sim::geo::ned_frame(geo.latitude, geo.longitude).down;
    const double height = geo.height.si();
    const FieldEye e = field_eye(eye, up, height, kPlanet);
    gpu::CloudRay ray{};
    ray.eye = {e.place[0], e.place[1], static_cast<float>(height)};
    ray.offset = {e.offset[0], e.offset[1]};
    ray.along = {static_cast<float>(sim::dot(dir, frame().east)),
                 static_cast<float>(sim::dot(dir, frame().north))};
    ray.climb = static_cast<float>(sim::dot(dir, up));
    ray.centre = static_cast<float>(kPlanet + height);
    ray.spread = 0.002F;
    return ray;
}

// A ray over the anchor, from a place in the field.
gpu::CloudRay ray_at(gpu::vec3 eye, gpu::vec3 dir) {
    gpu::CloudRay ray{};
    ray.eye = eye;
    ray.along = {dir.x, dir.y};
    ray.climb = dir.z;
    ray.centre = static_cast<float>(kPlanet) + eye.z;
    ray.spread = 0.002F;
    return ray;
}

gpu::CloudQuality numbers(Quality q) {
    const QualityNumbers n = quality_numbers(q);
    return {n.step, n.growth, n.sun_samples, n.sun_reach, n.detail, n.sun_detail};
}

// Sunlight of 1 on a surface that faces it, no sky and no ground.
gpu::CloudMarch march(const gpu::CloudRay& ray, gpu::vec3 dir, float start, float end,
                      Quality q = Quality::Target, int samples = 0) {
    const gpu::CloudLight light{sky().to_sun, gpu::cloud_phase(dot(dir, sky().to_sun)), {}, {}};
    return gpu::march_clouds(ray, light, numbers(q), kBase, kTop - kBase, start, end,
                             samples > 0 ? samples : static_cast<int>(effective_steps(0, q)));
}

gpu::vec3 direction(double azimuth, double elevation) {
    return {static_cast<float>(std::sin(azimuth * kRad) * std::cos(elevation * kRad)),
            static_cast<float>(std::cos(azimuth * kRad) * std::cos(elevation * kRad)),
            static_cast<float>(std::sin(elevation * kRad))};
}

constexpr std::array<Quality, 4> kQualities{Quality::Reference, Quality::High, Quality::Target,
                                            Quality::Low};

}  // namespace

float gpu::cloud_shape(vec3 at) {
    if (sky().made_up) {
        return std::clamp(sky().made_up(at), -VIPER_CLOUDS_SHAPE_SPAN_M, VIPER_CLOUDS_SHAPE_SPAN_M);
    }
    const Volume& v = shape_volume();
    const float height = static_cast<float>(v.size[2]) * VIPER_CLOUDS_TILE_M /
                         static_cast<float>(VIPER_CLOUDS_SHAPE_SIZE);
    const float stored = v.read({at.x / VIPER_CLOUDS_TILE_M, at.y / VIPER_CLOUDS_TILE_M,
                                 (at.z - kBase + VIPER_CLOUDS_SHAPE_FLOOR_M) / height},
                                0);
    return (stored * 2.0F - 1.0F) * VIPER_CLOUDS_SHAPE_SPAN_M;
}

float gpu::cloud_near(vec3 at) {
    return sky().made_up
               ? 0.0F
               : sky().map.read({at.x / VIPER_CLOUDS_MAP_M, at.y / VIPER_CLOUDS_MAP_M, 0.0F}, 2);
}

gpu::vec2 gpu::cloud_map(vec3 at) {
    if (sky().made_up) {
        return {0.0F, 1.0F};
    }
    const vec3 uvw{at.x / VIPER_CLOUDS_MAP_M, at.y / VIPER_CLOUDS_MAP_M, 0.5F};
    const Volume& v = sky().map;
    return {v.read(uvw, 0), v.read(uvw, 1)};
}

float gpu::cloud_lane_read(vec3 at, float slice) {
    if (sky().made_up) {
        return 0.0F;
    }
    constexpr int kSide = VIPER_CLOUDS_LANE_SIZE;
    const auto cell = [](float metres) {
        const auto i = static_cast<int>(std::floor(metres / VIPER_CLOUDS_MAP_M * kSide));
        return static_cast<std::size_t>(((i % kSide) + kSide) % kSide);
    };
    const std::size_t at_cell =
        (static_cast<std::size_t>(slice) * kSide + cell(at.y)) * kSide + cell(at.x);
    return static_cast<float>(sky().lanes[at_cell]) / 255.0F;
}

gpu::vec2 gpu::cloud_detail(vec3 at, float lod) {
    if (sky().made_up) {
        return CLOUD_DETAIL_MEAN;
    }
    const float level = std::clamp(lod, 0.0F, static_cast<float>(VIPER_CLOUDS_DETAIL_LEVELS - 1));
    const auto fine = static_cast<std::size_t>(level);
    const float part = level - static_cast<float>(fine);
    const std::size_t coarse = std::min<std::size_t>(fine + 1, VIPER_CLOUDS_DETAIL_LEVELS - 1);
    const auto& v = detail_volumes();
    return {mix(v[fine].read(at, 0), v[coarse].read(at, 0), part),
            mix(v[fine].read(at, 1), v[coarse].read(at, 1), part)};
}

float gpu::cloud_heads(vec3 at, float lod) {
    if (sky().made_up) {
        return CLOUD_HEADS_MEAN;
    }
    const float level = std::clamp(lod, 0.0F, static_cast<float>(VIPER_CLOUDS_DETAIL_LEVELS - 1));
    const auto fine = static_cast<std::size_t>(level);
    const std::size_t coarse = std::min<std::size_t>(fine + 1, VIPER_CLOUDS_DETAIL_LEVELS - 1);
    const auto& v = detail_volumes();
    return mix(v[fine].read(at, 2), v[coarse].read(at, 2), level - static_cast<float>(fine));
}

// The light volumes hold these at their cells; here they are worked out where they are asked for.
float gpu::cloud_sun_depth(vec3 at) {
    const float up = (kTop + CLOUD_LIGHT_ABOVE_M - at.z) / sky().to_sun.z;
    // In stretches with the steps the volume is filled with.
    const int stretches = static_cast<int>(up / 720.0F) + 1;
    const float stretch = up / static_cast<float>(stretches);
    float tau = 0.0F;
    for (int i = 0; i < stretches; ++i) {
        tau += cloud_sun_part(at + sky().to_sun * (static_cast<float>(i) * stretch), sky().to_sun,
                              stretch, kBase);
    }
    return tau;
}

gpu::vec2 gpu::cloud_openness(vec3 at) {
    vec2 open{0.0F, 0.0F};
    float all = 0.0F;
    for (int i = 0; i < CLOUD_WAYS; ++i) {
        const vec3 way = cloud_way(i);
        open.x += way.z * cloud_way_out(at, way, kBase, kTop);
        open.y += way.z * cloud_way_out(at, {way.x, way.y, -way.z}, kBase, kTop);
        all += way.z;
    }
    // The sun on the ground, straight below instead of where each way ends.
    const float ground = cloud_ground_lit(cloud_sun_depth({at.x, at.y, kBase - 40.0F}));
    return {open.x / all, open.y / all * ground};
}

gpu::vec3 gpu::cloud_sunlight(float /*t*/) {
    return {1.0F, 1.0F, 1.0F};
}

// --- Where the field lies -------------------------------------------------------------------

VIPER_TEST("clouds: a place in the world has one place in the field, whatever eye looks at it") {
    constexpr auto repeat = static_cast<double>(VIPER_CLOUDS_MAP_M);
    const auto apart = [](float a, float b) {
        const double d = static_cast<double>(a) - static_cast<double>(b);
        return std::abs(d - repeat * std::round(d / repeat));
    };
    // Over the anchor, where the field repeats (72,750 m east of it the eye's place jumps), and
    // 700 km away.
    for (const auto& [lat, lon] :
         {std::pair{36.12, -115.18}, std::pair{36.12, -114.8277}, std::pair{41.0, -121.0}}) {
        const sim::geo::Geodetic at{sim::degrees(lat), sim::degrees(lon), sim::metres(2600.0)};
        const sim::Vec3 eye = sim::geo::to_ecef(at);
        const sim::geo::NedFrame ned = sim::geo::ned_frame(at.latitude, at.longitude);
        // The other eye, the next frame, and a kilometre on.
        for (const double moved : {0.064, 2.67, 1000.0}) {
            const sim::Vec3 other = eye + ned.east * moved + ned.north * (0.3 * moved);
            for (int i = 0; i < 200; ++i) {
                const double azimuth = 0.7 * i;
                const double away = 50.0 + 200.0 * i;
                const sim::Vec3 world = eye + ned.north * (std::cos(azimuth) * away) +
                                        ned.east * (std::sin(azimuth) * away) +
                                        ned.down * (away * away / (2.0 * kPlanet) - 3.0 * i);
                const auto seen_from = [&world](const sim::Vec3& from) {
                    const double t = std::sqrt(sim::dot(world - from, world - from));
                    return gpu::cloud_ray_at(ray_from(from, sim::normalized(world - from)),
                                             static_cast<float>(t));
                };
                const gpu::vec3 a = seen_from(eye);
                const gpu::vec3 b = seen_from(other);
                // The planet's sphere is laid under each eye, so the height of a far place differs
                // a little: by 0.03 mm for each metre the eye moves, at 40 km.
                const double most = 0.03 + moved * 6e-5 * (away / 40000.0);
                CHECK(apart(a.x, b.x) < most);
                CHECK(apart(a.y, b.y) < most);
                CHECK(near(static_cast<double>(a.z), static_cast<double>(b.z), most));
            }
        }
    }
}

VIPER_TEST("clouds: clouds stand upright and keep their size far from the anchor") {
    for (const auto& [lat, lon, squeezed] :
         {std::tuple{36.12, -115.18, 1e-5}, std::tuple{37.5, -113.0, 2e-3},
          std::tuple{41.0, -121.0, 8e-3}}) {
        const auto place = [](double latitude, double longitude, double height) {
            const sim::Vec3 eye = sim::geo::to_ecef(
                {sim::degrees(latitude), sim::degrees(longitude), sim::metres(height)});
            return gpu::cloud_ray_at(ray_from(eye, {0.0, 0.0, 1.0}), 0.0F);
        };
        const gpu::vec3 base = place(lat, lon, kBaseM);
        const gpu::vec3 top = place(lat, lon, kTopM);
        CHECK(near(static_cast<double>(base.x), static_cast<double>(top.x), 0.5));
        CHECK(near(static_cast<double>(base.y), static_cast<double>(top.y), 0.5));
        CHECK(near(static_cast<double>(top.z - base.z), kTopM - kBaseM, 0.01));
        // About 100 m north, on the ground: 111.0 km a degree here.
        const gpu::vec3 north = place(lat + 0.0009, lon, 0.0);
        const gpu::vec3 here = place(lat, lon, 0.0);
        const sim::Vec3 a = sim::geo::to_ecef({sim::degrees(lat), sim::degrees(lon), {}});
        const sim::Vec3 b = sim::geo::to_ecef({sim::degrees(lat + 0.0009), sim::degrees(lon), {}});
        const double real = std::sqrt(sim::dot(b - a, b - a));
        const double drawn = std::hypot(static_cast<double>(north.x - here.x),
                                        static_cast<double>(north.y - here.y));
        CHECK(near(drawn / real, 1.0, squeezed + 5e-4));
    }
}

VIPER_TEST("clouds: the detail repeats with the field, so nothing jumps where that wraps") {
    const auto whole = [](float repeats) {
        return std::abs(repeats - std::round(repeats)) < 1e-3F;
    };
    constexpr float map = VIPER_CLOUDS_MAP_M;
    CHECK(whole(map / VIPER_CLOUDS_TILE_M));
    CHECK(whole(map / gpu::CLOUD_COARSE_M));
    CHECK(whole(map / gpu::CLOUD_CLOSE_M));
    // The fine one is turned by a 3-4-5 triangle.
    CHECK(whole(0.8F * map / gpu::CLOUD_FINE_M) && whole(0.6F * map / gpu::CLOUD_FINE_M));
    for (int i = 0; i < 300; ++i) {
        const auto n = static_cast<float>(i);
        const gpu::vec3 at{-40000.0F + 97.0F * n, 13.0F * n, kBase + 3.0F * n};
        const gpu::vec3 next{at.x + map, at.y - map, at.z};
        const auto density = [](gpu::vec3 p) {
            return static_cast<double>(
                gpu::cloud_point(p, gpu::cloud_map(p), kBase, 1.0F, 0.0F, gpu::CLOUD_DETAIL_CLOSE)
                    .density);
        };
        CHECK(near(density(at), density(next), 0.02));
    }
}

VIPER_TEST("clouds: the sun in the field is where it is over the eye, never on the horizon") {
    const sim::geo::Geodetic at{sim::degrees(37.0), sim::degrees(-114.0), sim::metres(0.0)};
    const sim::geo::NedFrame ned = sim::geo::ned_frame(at.latitude, at.longitude);
    for (const double height : {60.0, 10.0, 3.0, 0.0, -5.0}) {
        const sim::Vec3 sun = ned.north * (std::cos(1.0) * std::cos(height * kRad)) +
                              ned.east * (std::sin(1.0) * std::cos(height * kRad)) -
                              ned.down * std::sin(height * kRad);
        const render::float3 f = field_sun(sun, -ned.down);
        CHECK(near(static_cast<double>(dot(f, f)), 1.0, 1e-5));
        CHECK(near(static_cast<double>(f.z), std::max(std::sin(height * kRad), 0.035), 1e-6));
        CHECK(near(std::atan2(static_cast<double>(f.x), static_cast<double>(f.y)), 1.0, 0.03));
    }
    const render::float3 overhead = field_sun(-ned.down, -ned.down);
    CHECK(near(static_cast<double>(overhead.z), 1.0, 1e-6));
}

// --- The layer ------------------------------------------------------------------------------

VIPER_TEST("clouds: the shell is a height band around the planet, not a plane") {
    constexpr double top = kTopM;
    // Under the deck, straight up: in at the base, out at the top.
    Interval h = shell(600.0, 1.0);
    CHECK(near(h.enter, 1400.0, 0.5) && near(h.exit, 2500.0, 0.5));
    // Inside it, straight up and straight down.
    h = shell(2500.0, 1.0);
    CHECK(near(h.enter, 0.0, 0.0) && near(h.exit, 600.0, 0.5));
    h = shell(2500.0, -1.0);
    CHECK(near(h.enter, 0.0, 0.0) && near(h.exit, 500.0, 0.5));
    // Above it, looking down: in at the top, out at the base.
    h = shell(5000.0, -1.0);
    CHECK(near(h.enter, 1900.0, 0.5) && near(h.exit, 3000.0, 0.5));
    // Never inside: above it and looking up or level.
    CHECK(!(shell(5000.0, 1.0).exit > shell(5000.0, 1.0).enter));
    CHECK(!(shell(5000.0, 0.0).exit > shell(5000.0, 0.0).enter));
    // From inside, a level ray leaves through the top at the distance the curvature
    // gives, not never; from under the deck it reaches the base the same way.
    h = shell(2500.0, 0.0);
    CHECK(near(h.exit, far_root(2500.0, 0.0, top), 1.0));
    CHECK(h.exit > 80000.0 && h.exit < 95000.0);
    CHECK(near(shell(600.0, 0.0).enter, far_root(600.0, 0.0, kBaseM), 1.0));
}

VIPER_TEST("clouds: the march starts where the ray enters the layer and stays in it") {
    constexpr double top = kTopM;
    constexpr double tolerance = 2.0;  // m, the shader's floats
    const auto inside = [&](double height, double slack) {
        return height > kBaseM - slack && height < top + slack;
    };
    int marched = 0;
    for (const double eye :
         {100.0, 760.0, 1830.0, 1990.0, 2010.0, 2750.0, 3490.0, 3510.0, 9000.0}) {
        for (int half_degrees = -120; half_degrees <= 120; ++half_degrees) {
            const double mu = std::sin(half_degrees * 3.14159265358979 / 360.0);
            const Interval h = shell(eye, mu);
            if (h.exit <= h.enter || h.enter > kMaxRangeM) {
                // Nothing to march: right only if the ray meets no layer within range.
                for (int i = 0; i < 200; ++i) {
                    CHECK(!inside(height_along(eye, mu, kMaxRangeM * i / 200.0), -tolerance));
                }
                continue;
            }
            ++marched;
            for (int i = 0; i <= 24; ++i) {
                const double t = h.enter + (h.exit - h.enter) * i / 24.0;
                CHECK(inside(height_along(eye, mu, t), tolerance));
            }
            // It ends where the ray leaves the layer, and starts there or at the eye.
            CHECK(!inside(height_along(eye, mu, h.exit + 200.0), -tolerance) ||
                  h.exit > kMaxRangeM);
            CHECK(near(h.enter, 0.0, 0.0) ||
                  !inside(height_along(eye, mu, h.enter - 1.0), -tolerance));
        }
    }
    CHECK(marched > 500);
}

VIPER_TEST("clouds: the air over the anchor is clear") {
    const sim::geo::Geodetic at{sim::degrees(36.12), sim::degrees(-115.18), sim::metres(0.0)};
    const sim::Vec3 up = -sim::geo::ned_frame(at.latitude, at.longitude).down;
    const FieldEye eye = field_eye(sim::geo::to_ecef(at), up, 0.0, kPlanet);
    int cloudy = 0;
    for (int i = 0; i < 9000; ++i) {
        const double azimuth = 137.5 * i;
        const float away = 600.0F * std::sqrt(static_cast<float>(i) / 9000.0F);
        const gpu::vec3 way = direction(azimuth, 0.0);
        const gpu::vec3 place{eye.place[0] + away * way.x, eye.place[1] + away * way.y,
                              kBase - 50.0F + 100.0F * static_cast<float>(i % 28)};
        cloudy += gpu::cloud_point(place, gpu::cloud_map(place), kBase, 12.0F, 0.0F,
                                   gpu::CLOUD_DETAIL_FINE)
                              .density > 0.0F
                      ? 1
                      : 0;
    }
    CHECK(cloudy == 0);
}

// --- Shape and density ----------------------------------------------------------------------

VIPER_TEST(
    "clouds: coverage is the share of the sky with cloud overhead, up to the most there is") {
    constexpr int kSide = 90;
    double last = 0.0;
    for (const double coverage :
         {0.0, 0.05, kSmallCumulus.coverage, 0.18, field().greatest_coverage()}) {
        sky() = Sky{coverage};
        int covered = 0;
        for (int i = 0; i < kSide * kSide; ++i) {
            const int row = i / kSide;
            const float cell = VIPER_CLOUDS_MAP_M / static_cast<float>(kSide);
            constexpr float kStep = 25.0F;
            float tau = 0.0F;
            for (int k = 0; k < 50; ++k) {
                const gpu::vec3 at{static_cast<float>(i % kSide) * cell,
                                   static_cast<float>(row) * cell,
                                   kBase - 40.0F + kStep * static_cast<float>(k)};
                const gpu::CloudPoint cloud = gpu::cloud_point(at, gpu::cloud_map(at), kBase, 12.0F,
                                                               0.0F, gpu::CLOUD_DETAIL_FINE);
                tau += kStep * gpu::CLOUD_EXTINCTION * cloud.density;
            }
            covered += tau > 0.1F ? 1 : 0;
        }
        const double share = static_cast<double>(covered) / (kSide * kSide);
        CHECK(near(share, coverage, coverage == 0.0 ? 0.0 : 0.02));
        CHECK(coverage == 0.0 || share > last);
        last = share;
    }
    sky() = Sky{};
}

VIPER_TEST(
    "clouds: no cloud ends in a wall, neither beside one left out nor where the detail ends") {
    int cloudy = 0;
    for (const double coverage : {0.5 * kSmallCumulus.coverage, kSmallCumulus.coverage}) {
        sky() = Sky{coverage};
        for (int i = 0; i < 250000; ++i) {
            const auto n = static_cast<double>(i);
            const gpu::vec3 at{static_cast<float>(std::fmod(n * 7919.31, 81920.0)),
                               static_cast<float>(std::fmod(n * 1237.17, 81920.0)),
                               kBase + static_cast<float>(std::fmod(n * 37.7, 1100.0))};
            const auto look = [](gpu::vec3 p) {
                return gpu::cloud_point(p, gpu::cloud_map(p), kBase, 1.0F, 0.0F,
                                        gpu::CLOUD_DETAIL_CLOSE);
            };
            const gpu::CloudPoint here = look(at);
            if (here.inside < -30.0F) {
                continue;
            }
            ++cloudy;
            gpu::vec3 step = i % 3 == 0 ? gpu::vec3{0.0F, 0.0F, 2.0F} : direction(n, 0.0) * 2.0F;
            // On a shorter and shorter way a slope changes less and less, a wall does not.
            gpu::vec3 from = at;
            float before = here.density;
            float after = look(at + step).density;
            for (int halved = 0; halved < 3; ++halved) {
                step = step * 0.5F;
                const float middle = look(from + step).density;
                if (std::abs(after - middle) > std::abs(middle - before)) {
                    from = from + step;
                    before = middle;
                } else {
                    after = middle;
                }
            }
            CHECK(std::abs(after - before) < 0.14F);
        }
    }
    CHECK(cloudy > 20000);
    sky() = Sky{};
}

VIPER_TEST("clouds: no cloud is nearer than the lanes and the shape say") {
    // A ray goes on by these distances without looking.
    int far = 0;
    int looked = 0;
    int in_cloud = 0;
    for (const double coverage : {0.05, kSmallCumulus.coverage, field().greatest_coverage()}) {
        sky() = Sky{coverage};
        for (int i = 0; i < 20000; ++i) {
            const auto n = static_cast<float>(i);
            const gpu::vec3 from{std::fmod(n * 7919.0F, VIPER_CLOUDS_MAP_M) - 40000.0F,
                                 std::fmod(n * 1237.0F, VIPER_CLOUDS_MAP_M),
                                 kBase - 40.0F + std::fmod(n * 37.0F, 1200.0F)};
            const auto thick = [](gpu::vec3 at) {
                return gpu::cloud_point(at, gpu::cloud_map(at), kBase, 4.0F, 0.0F, 3).density >
                       0.01F;
            };
            const auto look = [&](gpu::vec3 dir, float metres) {
                for (int k = 1; k <= 6 && metres > 0.0F; ++k) {
                    ++looked;
                    in_cloud += thick(from + dir * (metres * static_cast<float>(k) / 6.0F)) ? 1 : 0;
                }
            };
            // Level, rising and coming down.
            const gpu::vec3 dir = direction(31.0 * i, 4.0 * (i % 3 - 1));
            const float level = std::hypot(dir.x, dir.y);
            const float lane = gpu::cloud_lane(from, kBase, kTop - kBase,
                                               gpu::cloud_eighth({dir.x, dir.y}), dir.z, level);
            CHECK(lane >= 0.0F);
            look(dir, lane);
            look(direction(31.0 * i, 13.0 * i),
                 gpu::cloud_point(from, gpu::cloud_map(from), kBase, 4.0F, 0.0F, 3).clear);
            far += lane > 1000.0F ? 1 : 0;
        }
    }
    CHECK(far > 5000);
    // Only the tips of a few threads: VIPER_CLOUDS_CLEAR_M.
    CHECK(in_cloud < looked / 10000);
    sky() = Sky{};
}

VIPER_TEST("clouds: the detail moves the surface no further than the empty space is counted from") {
    const std::array<Volume, VIPER_CLOUDS_DETAIL_LEVELS>& detail = detail_volumes();
    CHECK(detail.size() > 1);
    // A shape that is this far away everywhere, so that only the detail makes cloud.
    const auto cloudy = [](float away, float solid) {
        int found = 0;
        for (int i = 0; i < 300000; ++i) {
            const auto n = static_cast<double>(i);
            const gpu::vec3 at{static_cast<float>(std::fmod(n * 7919.31, 81920.0)),
                               static_cast<float>(std::fmod(n * 1237.17, 81920.0)),
                               kBase + away + static_cast<float>(std::fmod(n * 37.7, 1000.0))};
            const float drawn_in =
                (gpu::cloud_shape(at) + away) / (2.0F * VIPER_CLOUDS_SHAPE_SPAN_M);
            found += gpu::cloud_point(at, {drawn_in, solid}, kBase, 1.0F, 0.0F, 3).density > 0.0F
                         ? 1
                         : 0;
        }
        return found;
    };
    CHECK(cloudy(VIPER_CLOUDS_SWING_M, 0.0F) == 0 && cloudy(VIPER_CLOUDS_SWING_M, 1.0F) == 0);
    CHECK(cloudy(VIPER_CLOUDS_CLEAR_M, 0.0F) < 1000 && cloudy(VIPER_CLOUDS_CLEAR_M, 0.4F) == 0);
    CHECK(cloudy(VIPER_CLOUDS_CLEAR_M, 0.8F) == 0 && cloudy(VIPER_CLOUDS_CLEAR_M, 1.0F) == 0);
    // The heads do move that far: the bound is not idle.
    CHECK(cloudy(50.0F, 1.0F) > 300);
}

VIPER_TEST("clouds: a base is solid in its middle and thins out to its sides") {
    std::array<double, 2> depth{};
    std::array<int, 2> columns{};
    for (int i = 0; i < 60000; ++i) {
        const auto n = static_cast<double>(i);
        const float x = static_cast<float>(std::fmod(n * 7919.31, 81920.0));
        const float y = static_cast<float>(std::fmod(n * 1237.17, 81920.0));
        const gpu::vec2 map = gpu::cloud_map({x, y, kBase});
        const float side =
            gpu::cloud_shape({x, y, kBase + 60.0F}) - 2.0F * VIPER_CLOUDS_SHAPE_SPAN_M * map.x;
        if (map.y < 0.8F || side < 10.0F || (side > 70.0F && side < 220.0F)) {
            continue;
        }
        const std::size_t middle = side > 100.0F ? 1 : 0;
        ++columns[middle];
        for (int k = 0; k < 15; ++k) {
            const float z = -50.0F + 20.0F * static_cast<float>(k);
            const gpu::vec3 at{x, y, kBase + z};
            const float density = gpu::cloud_point(at, map, kBase, 4.0F, 0.0F, 2).density;
            depth[middle] += static_cast<double>(20.0F * gpu::CLOUD_EXTINCTION * density);
            // Flat below, everywhere.
            CHECK(z > -40.0F || density <= 0.0F);
        }
    }
    CHECK(columns[0] > 300 && columns[1] > 100);
    const double sides = depth[0] / columns[0];
    const double middle = depth[1] / columns[1];
    CHECK(sides < 2.5 && middle > 5.0);
}

// --- Light ----------------------------------------------------------------------------------

VIPER_TEST("clouds: the light volume's layers add up to the way to the sun") {
    // Down the layers as clouds_sun.comp goes, with nothing lost between two cells.
    sky().to_sun = direction(30.0, 40.0);
    const gpu::vec3 to_sun = sky().to_sun;
    constexpr auto layers = static_cast<float>(VIPER_CLOUDS_SUN_LAYERS);
    const float step = gpu::cloud_light_height(1.0F, layers, kBase, kTop - kBase) -
                       gpu::cloud_light_height(0.0F, layers, kBase, kTop - kBase);
    int cloudy = 0;
    for (int i = 0; i < 40; ++i) {
        gpu::vec3 at{9169.0F + 100.0F * static_cast<float>(i), 4100.0F,
                     gpu::cloud_light_height(0.0F, layers, kBase, kTop - kBase)};
        CHECK(near(static_cast<double>(gpu::cloud_light_level(at.z, kBase, kTop - kBase)),
                   0.5 / static_cast<double>(layers), 1e-5));
        const float whole = gpu::cloud_sun_depth(at);
        float sum = 0.0F;
        for (int l = 0; l < VIPER_CLOUDS_SUN_LAYERS; ++l) {
            sum += gpu::cloud_sun_part(at, to_sun, step / to_sun.z, kBase);
            at = at + to_sun * (step / to_sun.z);
        }
        CHECK(near(static_cast<double>(sum), static_cast<double>(whole),
                   0.05 * static_cast<double>(whole) + 0.3));
        cloudy += whole > 1.0F ? 1 : 0;
    }
    CHECK(cloudy > 5);
    sky() = Sky{};
}

VIPER_TEST("clouds: a closed deck never sends back more sunlight than falls on it") {
    sky().made_up = [](gpu::vec3 at) { return std::min(at.z - kBase, kTop - at.z); };
    for (const double height : {90.0, 60.0, 43.0, 30.0, 20.0, 10.0, 5.0, 3.0}) {
        sky().to_sun = direction(0.0, height);
        double back = 0.0;
        constexpr int kRings = 6;
        constexpr int kTurns = 12;
        for (int i = 0; i < kRings * kTurns; ++i) {
            const int ring = i / kTurns;
            const double down = std::asin(std::sqrt((ring + 0.5) / kRings)) / kRad;
            const gpu::vec3 dir = direction(360.0 * (i % kTurns + 0.5) / kTurns, -down);
            const gpu::CloudMarch seen =
                march(ray_at({0.0F, 0.0F, 3600.0F}, dir), dir, 100.0F, 40000.0F);
            CHECK(seen.transmittance < 0.01F);
            back += static_cast<double>(seen.light.x) * kPi / (kRings * kTurns);
        }
        const double share = back / static_cast<double>(sky().to_sun.z);
        CHECK(share < 1.0);
        CHECK(share > 0.4);
    }
    sky() = Sky{};
}

VIPER_TEST(
    "clouds: sunlit sides are bright, the far ones darker, and rims glow against a low sun") {
    // Mean light of the opaque rays, and the most of any, over a white surface that faces the sun.
    const auto look = [](double azimuth, double elevation, float eye_height) {
        const gpu::vec3 dir = direction(azimuth, elevation);
        double sum = 0.0;
        double most = 0.0;
        int opaque = 0;
        for (int i = 0; i < 700; ++i) {
            const auto n = static_cast<float>(i);
            const gpu::vec3 eye{std::fmod(n * 7919.0F, VIPER_CLOUDS_MAP_M),
                                std::fmod(n * 1237.0F, VIPER_CLOUDS_MAP_M), eye_height};
            const Interval in = shell(static_cast<double>(eye_height), static_cast<double>(dir.z));
            const gpu::CloudMarch seen = march(ray_at(eye, dir), dir, static_cast<float>(in.enter),
                                               static_cast<float>(std::min(in.exit, 15000.0)));
            const double light = static_cast<double>(seen.light.x) * kPi;
            most = std::max(most, light);
            if (seen.transmittance < 0.02F) {
                sum += light;
                ++opaque;
            }
        }
        CHECK(opaque > 15);
        return std::pair{sum / opaque, most};
    };
    sky().to_sun = direction(0.0, 43.0);
    const auto lit = look(180.0, 0.0, 2650.0F);
    const auto shaded = look(0.0, 0.0, 2650.0F);
    const auto below = look(90.0, 45.0, 700.0F);
    CHECK(lit.first > 0.35 && lit.first < 0.6);
    CHECK(lit.first > shaded.first && shaded.first > 1.5 * below.first);
    CHECK(below.first > 0.1);
    // No cloud is brighter than white, but for the light that goes on almost straight.
    CHECK(lit.second < 0.9);
    sky().to_sun = direction(0.0, 3.0);
    const auto low_lit = look(180.0, 0.0, 2650.0F);
    const auto against = look(0.0, 0.0, 2650.0F);
    CHECK(low_lit.second < 0.9);
    CHECK(against.second > 1.5);
    CHECK(against.first < low_lit.first);
    sky() = Sky{};
}

// --- The march ------------------------------------------------------------------------------

VIPER_TEST("clouds: every quality sees as much cloud as a very fine march") {
    sky().to_sun = direction(-108.0, 43.0);
    gpu::CloudQuality fine = numbers(Quality::Reference);
    fine.step = 0.35F;
    std::array<double, 4> wrong{};
    int cloudy = 0;
    constexpr int kRays = 300;
    for (int i = 0; i < kRays; ++i) {
        const gpu::vec3 dir = direction(1.3 * i, -6.0 + 0.03 * i);
        const gpu::CloudRay ray = ray_at({9169.0F, 2641.0F, 2715.0F}, dir);
        const Interval in = shell(2715.0, static_cast<double>(dir.z));
        const auto end = static_cast<float>(std::min(in.exit, 60000.0));
        const gpu::CloudLight light{sky().to_sun, {}, {}, {}};
        const double exact = static_cast<double>(
            gpu::march_clouds(ray, light, fine, kBase, kTop - kBase, 0.0F, end, 20000)
                .transmittance);
        for (std::size_t q = 0; q < kQualities.size(); ++q) {
            const double seen =
                static_cast<double>(march(ray, dir, 0.0F, end, kQualities[q]).transmittance);
            wrong[q] += std::abs(seen - exact) / kRays;
        }
        cloudy += exact < 0.9 ? 1 : 0;
    }
    CHECK(cloudy > 40);
    CHECK(wrong[0] < 0.005 && wrong[1] < 0.008 && wrong[2] < 0.012 && wrong[3] < 0.016);
    sky() = Sky{};
}

VIPER_TEST("clouds: a ray gets to its end however few looks it has") {
    for (const int samples : {8, 64, 96, 128, 256}) {
        for (const float start : {0.0F, 300.0F, 20000.0F}) {
            for (const float end : {start + 50.0F, start + 4000.0F, 100000.0F}) {
                // Every third look is one that brings it no further.
                float t = start;
                for (int left = samples; left > 0; --left) {
                    t += left % 3 == 2 ? 0.0F
                                       : gpu::cloud_pace(t, end, static_cast<float>(left),
                                                         static_cast<float>(samples));
                }
                CHECK(t > end - 0.01F * end);
            }
        }
    }
    // With looks to spare it does not hurry: near clouds are looked at closely.
    CHECK(gpu::cloud_pace(1500.0F, 100000.0F, 120.0F, 128.0F) < 25.0F);
}

VIPER_TEST("clouds: the looks a setting has are enough to lose no cloud, near or far") {
    // Against short steps through everything, with the edges as wide as the march makes them.
    const auto exact = [](const gpu::CloudRay& ray, float start, float end) {
        float depth = 0.0F;
        for (float t = start; t < end && depth < 6.0F;) {
            const float step = std::clamp(0.0016F * t, 6.0F, 50.0F);
            const gpu::vec3 at = gpu::cloud_ray_at(ray, t + 0.5F * step);
            const float footprint = ray.spread * t;
            const gpu::CloudPoint c =
                gpu::cloud_point(at, gpu::cloud_map(at), kBase, std::max(footprint, step),
                                 gpu::cloud_edge(footprint, t), 2);
            const float sigma = gpu::CLOUD_EXTINCTION * c.density;
            depth += sigma / (1.0F + 2.0F * sigma * footprint) * step;
            t += std::max(step, 0.8F * c.clear);
        }
        return std::exp(-depth);
    };
    for (const double coverage : {0.03, kSmallCumulus.coverage, field().greatest_coverage()}) {
        sky() = Sky{coverage};
        std::array<double, 4> wrong{};
        std::array<int, 4> lost{};
        int cloudy = 0;
        constexpr int kRays = 900;
        for (int i = 0; i < kRays; ++i) {
            const auto n = static_cast<float>(i);
            // Below, between and just above, most of them close to level: those look most often.
            const float height =
                std::array{760.0F, 2030.0F, 2715.0F, 3350.0F}[static_cast<std::size_t>(i % 4)];
            const gpu::vec3 dir = direction(37.7 * i, (i % 7 - 3) * (i % 3 == 0 ? 2.0 : 0.3));
            const gpu::CloudRay ray = ray_at(
                {std::fmod(n * 7919.0F, 40000.0F), std::fmod(n * 1237.0F, 40000.0F), height}, dir);
            const gpu::vec2 in =
                gpu::shell_first_piece(static_cast<float>(kPlanet), height, dir.z,
                                       kBase - gpu::CLOUD_BELOW_M, kTop + gpu::CLOUD_ABOVE_M);
            const float end = std::min(in.y, 100000.0F);
            if (end <= in.x) {
                continue;
            }
            const float through = exact(ray, in.x, end);
            cloudy += through < 0.9F ? 1 : 0;
            const gpu::CloudLight light{sky().to_sun, {}, {}, {}};
            for (std::size_t q = 0; q < kQualities.size(); ++q) {
                gpu::CloudQuality unlit = numbers(kQualities[q]);
                unlit.sun_samples = 0;
                unlit.detail = 2;
                const auto steps = static_cast<int>(effective_steps(0, kQualities[q]));
                const float seen =
                    gpu::march_clouds(ray, light, unlit, kBase, kTop - kBase, in.x, end, steps)
                        .transmittance;
                wrong[q] += static_cast<double>(std::abs(seen - through)) / kRays;
                lost[q] += seen > through + 0.3F ? 1 : 0;
            }
        }
        CHECK(cloudy > (coverage < 0.1 ? 100 : 300));
        CHECK(wrong[0] < 0.01 && wrong[1] < 0.012 && wrong[2] < 0.015 && wrong[3] < 0.03);
        CHECK(lost[0] <= 5 && lost[1] <= 9 && lost[2] <= 12 && lost[3] <= 22);
    }
    sky() = Sky{};
}

VIPER_TEST("clouds: a cloud keeps its brightness while the eye comes nearer") {
    sky().to_sun = direction(-108.0, 43.0);
    // Along rays towards the large cloud north of the anchor: what lies on them stays the same.
    for (const Quality q : {Quality::Target, Quality::Low}) {
        int steady = 0;
        int frames = 0;
        for (const double azimuth : {-6.0, -2.0, 0.0, 3.0, 5.0}) {
            const gpu::vec3 dir = direction(azimuth, 1.0);
            double before = 0.0;
            for (int frame = 0; frame < 80; ++frame) {
                const float gone = 2.67F * static_cast<float>(frame);  // 200 m/s, 75 a second
                const gpu::vec3 eye{9169.0F + dir.x * gone, 2641.0F + dir.y * gone,
                                    2500.0F + dir.z * gone};
                const gpu::CloudMarch seen = march(ray_at(eye, dir), dir, 0.0F, 8000.0F, q);
                CHECK(seen.transmittance < 0.05F);
                const auto light = static_cast<double>(seen.light.x);
                if (frame > 0) {
                    ++frames;
                    steady += near(light / before, 1.0, 0.01) ? 1 : 0;
                    CHECK(near(light / before, 1.0, 0.04));
                }
                before = light;
            }
        }
        CHECK(steady > 0.98 * frames);
    }
    sky() = Sky{};
}

VIPER_TEST("clouds: a thin sheet does not come and go as the eye comes nearer") {
    // Denser than any real skin and thinner than a step of the search.
    sky().made_up = [](gpu::vec3 at) { return 30.0F - std::abs(at.y - 5000.0F); };
    sky().to_sun = direction(0.0, 43.0);
    const gpu::vec3 dir = direction(0.0, 0.0);
    float before = 0.0F;
    for (int frame = 0; frame < 1500; ++frame) {
        const gpu::vec3 eye{0.0F, 2.67F * static_cast<float>(frame), 2700.0F};
        const float through = march(ray_at(eye, dir), dir, 0.0F, 9000.0F).transmittance;
        CHECK(through < 0.9F);
        CHECK(frame == 0 || std::abs(through - before) < 0.01F);
        before = through;
    }
    sky() = Sky{};
}

VIPER_TEST("clouds: the march ends at the surface, starts at the eye and stops at its limit") {
    sky().made_up = [](gpu::vec3) { return 200.0F; };
    sky().to_sun = direction(0.0, 43.0);
    const gpu::vec3 dir = direction(0.0, 0.0);
    const gpu::CloudRay ray = ray_at({0.0F, 0.0F, 2900.0F}, dir);
    for (const float surface : {0.8F, 5.0F, 20.0F, 40.0F}) {
        const gpu::CloudMarch seen = march(ray, dir, 0.0F, surface);
        const double density =
            static_cast<double>(gpu::cloud_point(ray.eye, {0, 1}, kBase, 1.0F, 0.0F, 1).density);
        CHECK(near(static_cast<double>(seen.transmittance),
                   std::exp(-density * static_cast<double>(gpu::CLOUD_EXTINCTION * surface)),
                   0.02));
        CHECK(seen.light.x > 0.0F && seen.distance > 0.0F && seen.distance < surface);
    }
    for (const int samples : {4, 8, 40}) {
        const gpu::CloudMarch seen = march(ray, dir, 0.0F, 90000.0F, Quality::Target, samples);
        CHECK(seen.transmittance >= 0.0F && seen.transmittance < 1.0F);
    }
    // Nothing there: nothing seen.
    sky().made_up = [](gpu::vec3) { return -200.0F; };
    CHECK(march(ray, dir, 0.0F, 90000.0F).transmittance >= 1.0F);
    sky() = Sky{};
}

// --- The upsample and the settings ----------------------------------------------------------

VIPER_TEST("clouds: a pixel beside a ridge or the cockpit takes the cloud its own depth sees") {
    using gpu::near_march_weight;
    using gpu::wide_march_weight;
    constexpr float sky = 1.0e7F;
    constexpr float ridge = 6000.0F;
    constexpr float cockpit = 0.8F;
    const auto none_of_four_fits = [](float stopped, float here) {
        return near_march_weight(1.0F, stopped, here) < gpu::MARCH_NONE_FITS;
    };
    // The march pixel holding a pixel has a bilinear weight of at least a quarter.
    for (const float here : {cockpit, 300.0F, ridge, 40000.0F, sky}) {
        CHECK(near_march_weight(0.25F, here, here) > gpu::MARCH_NONE_FITS);
    }
    for (const auto& [here, edge] : {std::pair{sky, ridge}, std::pair{sky, cockpit},
                                     std::pair{ridge, cockpit}, std::pair{40000.0F, ridge}}) {
        CHECK(none_of_four_fits(edge, here));
        // One further out that fits outweighs all fifteen others together.
        CHECK(wide_march_weight(2.0F, 2.0F, here, here) >
              3.0F * 15.0F * wide_march_weight(0.5F, 0.5F, edge, here));
        // Without one, what is in front of the edge is in front of the pixel too.
        CHECK(wide_march_weight(0.5F, 0.5F, edge, here) > 0.0F);
        // The other way round the march saw past the pixel: never.
        CHECK(none_of_four_fits(here, edge));
        CHECK(near(static_cast<double>(wide_march_weight(0.0F, 0.0F, here, edge)), 0.0, 0.0));
    }
}

VIPER_TEST("clouds: the smoothing takes far clouds together, but not across a ridge") {
    using gpu::smooth_fit;
    using gpu::smooth_weight;
    // Near cloud 1 2 1 across, far cloud over five pixels.
    CHECK(near(static_cast<double>(smooth_weight(1.0F, 0.0F, 2000.0F)), 0.5, 1e-6));
    CHECK(near(static_cast<double>(smooth_weight(2.0F, 0.0F, 6000.0F)), 0.0, 1e-6));
    CHECK(smooth_weight(2.0F, 0.0F, 6300.0F) < 0.01F);
    CHECK(smooth_weight(2.0F, 0.0F, 60000.0F) > 0.4F);
    // The ground behind far clouds is far apart in two pixels one above the other: no matter.
    CHECK(near(static_cast<double>(smooth_fit(90000.0F, 50000.0F, 70000.0F, 52000.0F)), 1.0, 0.0));
    // A ridge or the cockpit in front of the cloud: nothing gets across, either way.
    CHECK(smooth_fit(1.0e7F, 20000.0F, 6000.0F, 0.0F) < 0.01F);
    CHECK(smooth_fit(0.8F, 0.0F, 1.0e7F, 20000.0F) < 0.01F);
    CHECK(smooth_fit(6000.0F, 5900.0F, 1.0e7F, 5900.0F) < 0.01F);
    // Thin cloud before the ridge and more behind it: what ends behind stays there.
    CHECK(smooth_fit(1.0e7F, 13000.0F, 10000.0F, 2100.0F) < 0.01F);
}

VIPER_TEST("clouds: the settings go from dear to cheap, and their names give them back") {
    double rays = 2.0;
    int sun = 7;
    std::uint32_t steps = 257;
    for (const Quality q : kQualities) {
        CHECK(parse_quality(quality_name(q)) == q);
        const QualityNumbers n = quality_numbers(q);
        CHECK(n.march_scale < rays && n.march_scale >= 0.25);
        CHECK(n.sun_samples <= sun && n.sun_samples > 0);
        rays = n.march_scale;
        sun = n.sun_samples;
        // The GPU's time hangs on the longest rays: none of the settings to fly with has more.
        CHECK(n.steps < steps && (n.steps <= 200 || q == Quality::Reference));
        steps = n.steps;
        CHECK(effective_steps(0, q) == n.steps && effective_steps(300, q) == 300);
        CHECK(near(effective_scale(0.0, q), n.march_scale, 0.0));
        CHECK(near(effective_scale(0.3, q), 0.3, 0.0));
    }
    CHECK(!parse_quality("crude") && !parse_quality(""));
    CHECK(effective_steps(1, Quality::Low) == 4);
    CHECK(effective_steps(5000, Quality::Low) == kMostSteps);
}

VIPER_TEST("clouds: the march image is the target scaled, never empty") {
    CHECK((march_extent({1920, 1080}, 0.5) == Extent2{960, 540}));
    CHECK((march_extent({1920, 1080}, 1.0) == Extent2{1920, 1080}));
    CHECK((march_extent({1920, 1080}, 4.0) == Extent2{1920, 1080}));
    CHECK((march_extent({3, 3}, 0.05) == Extent2{1, 1}));
}

VIPER_TEST("clouds: in a headset the march is sized by angle, not by the eye image") {
    // A square eye of 100 degrees: 2 tan 50 of tangent across.
    const std::array<render::Fov, 2> eyes{render::Fov{1.19, 1.19, 1.19, 1.19},
                                          render::Fov{1.19, 1.19, 1.19, 1.19}};
    // 2.38 / (2 * 1.069167e-3) = 1113 march pixels at scale 0.5, whatever the eye image is.
    CHECK((march_extent_by_angle({2560, 2560}, eyes, 0.5) == Extent2{1113, 1113}));
    CHECK((march_extent_by_angle({3600, 3600}, eyes, 0.5) == Extent2{1113, 1113}));
    CHECK((march_extent_by_angle({3600, 3600}, eyes, 1.0) == Extent2{2226, 2226}));
    // Never finer than the eye image, never coarser than a quarter of it.
    CHECK((march_extent_by_angle({800, 800}, eyes, 0.5) == Extent2{800, 800}));
    CHECK((march_extent_by_angle({8000, 8000}, eyes, 0.5) == Extent2{2000, 2000}));
    // The finest axis of any eye sets the one image; the target's shape is kept.
    const std::array<render::Fov, 2> uneven{render::Fov{1.0, 1.0, 1.0, 1.0},
                                            render::Fov{1.0, 1.4, 1.0, 1.0}};
    const Extent2 e = march_extent_by_angle({2400, 2400}, uneven, 0.5);
    CHECK((e == Extent2{1122, 1122}));
}
