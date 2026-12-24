// The clouds feature's pure parts (PR 2): the noise bake, the world-anchored
// dither, the noise coordinates, and what the shaders compute themselves: the
// layer's shell and density (clouds_shape.h), the light and the march
// (clouds_ray.h) and the upsample's weights (clouds_upsample.h). No GPU.
#include "test_harness.hpp"

#include <viper/render/clouds.hpp>
#include <viper/sim/geo.hpp>

#include <algorithm>
#include <array>
#include <clouds_ray.h>
#include <clouds_upsample.h>
#include <cmath>
#include <cstdint>
#include <functional>
#include <utility>
#include <vector>

using namespace viper;
using namespace viper::render::clouds;

namespace {

constexpr double kPlanet = 6360000.0;
constexpr auto kExtinction = static_cast<double>(render::gpu::CLOUD_EXTINCTION);
constexpr double kPi = 3.14159265358979;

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

// clouds_shape.h's shell for the layer as it is drawn, in the shader's floats.
Interval shell(double eye_h, double mu) {
    const render::gpu::vec2 piece = render::gpu::shell_first_piece(
        static_cast<float>(kPlanet), static_cast<float>(eye_h), static_cast<float>(mu),
        static_cast<float>(kBaseHeightM), static_cast<float>(kBaseHeightM + kThicknessM));
    return {static_cast<double>(piece.x), static_cast<double>(piece.y)};
}

// Height above the planet at distance t along the ray.
double height_along(double eye_h, double mu, double t) {
    const double c = kPlanet + eye_h;
    return std::sqrt(c * c + 2.0 * c * mu * t + t * t) - kPlanet;
}

float layer_density(render::gpu::vec3 q, float hf, float offset, Quality quality) {
    const float body = render::gpu::cloud_body(q, hf, offset);
    return quality == Quality::Target ? render::gpu::cloud_detail(q, body) : body;
}

// What the shaders' march meets in these tests: signed density along the ray, the same towards the
// sun, the phase, and the radiance of sky and ground scattered to the eye (none if empty). The
// illuminance of a surface that faces the sun is 1.
struct RayScene {
    std::function<float(float)> density;
    std::function<float(float, float)> sun_density;
    float phase = 0.0F;
    std::function<float(float)> ambient;
};
RayScene ray_scene;

render::gpu::CloudMarch march(float start, float end, double climb = 0.0,
                              std::uint32_t samples = kDefaultSteps) {
    return render::gpu::march_clouds(start, end, static_cast<float>(climb),
                                     static_cast<int>(samples), 1.0F);
}

// A cloud along the ray whose density rises over `ramp` metres from its near edge to `most`, and
// falls the same way to its far edge; below 0 outside as steeply.
std::function<float(float)> cloud_between(float near_edge, float far_edge, float ramp, float most) {
    return [=](float t) {
        const float in = std::min(t - near_edge, far_edge - t) / ramp;
        return std::clamp(in * most, -1.0F, most);
    };
}

double exact_transmittance(const std::function<float(float)>& density, float start, float end) {
    double sum = 0.0;
    const auto metres = static_cast<int>(end - start);
    for (int i = 0; i < metres; ++i) {
        const float t = start + 0.5F + static_cast<float>(i);
        sum += std::max(static_cast<double>(density(t)), 0.0);
    }
    return std::exp(-sum * kExtinction);
}

// Mean brightness of the clouds that hide what is behind them, as a share of a white matt surface
// lying flat in the same light, for rays from `eye_h` at `elevation` and `from_sun` degrees of
// azimuth away from the sun, over 100 km of the broken sky.
double cloud_brightness(Quality quality, double eye_h, double elevation, double from_sun) {
    constexpr double kRad = kPi / 180.0;
    constexpr double kSunElevation = 43.24 * kRad;
    // What the renderer's sky and desert ground give at that hour, as a share of the sun's.
    constexpr float kSky = 0.057F;
    constexpr float kGround = 0.22F;
    const auto offset = static_cast<float>(cover_offset(quality, 0.4));
    double sum = 0.0;
    int opaque = 0;
    for (int i = 0; i < 400; ++i) {
        const int row = i / 20;
        const int column = i % 20;
        const double lat = 36.1 + 0.9 * (column / 19.0 - 0.5);
        const double lon = -115.2 + 1.1 * (row / 19.0 - 0.5);
        const sim::geo::Geodetic at{sim::degrees(lat), sim::degrees(lon), sim::metres(eye_h)};
        const sim::geo::NedFrame ned = sim::geo::ned_frame(at.latitude, at.longitude);
        const auto direction = [&ned](double azimuth, double up) {
            return render::to_float(ned.north * (std::cos(azimuth) * std::cos(up)) +
                                    ned.east * (std::sin(azimuth) * std::cos(up)) -
                                    ned.down * std::sin(up));
        };
        const double sun_azimuth = 160.4 * kRad;
        const render::float3 sun = direction(sun_azimuth, kSunElevation);
        const render::float3 ray = direction(sun_azimuth + from_sun * kRad, elevation * kRad);
        const render::float3 up = render::to_float(-ned.down);
        const std::array<float, 3> origin = noise_origin(eye_cell(sim::geo::to_ecef(at)));
        const auto layer_share = [&](render::float3 rel) {
            const auto centre = static_cast<float>(kPlanet + eye_h);
            const render::float3 p = up * centre + rel;
            const float h =
                static_cast<float>(eye_h) +
                (2.0F * centre * dot(rel, up) + dot(rel, rel)) / (std::sqrt(dot(p, p)) + centre);
            return (h - static_cast<float>(kBaseHeightM)) / static_cast<float>(kThicknessM);
        };
        const auto density_at = [&, quality, offset](render::float3 rel) {
            const auto scale = static_cast<float>(1.0 / kNoiseTileM);
            return layer_density(render::float3{origin[0], origin[1], origin[2]} + rel * scale,
                                 layer_share(rel), offset, quality);
        };
        ray_scene.density = [&](float t) { return density_at(ray * t); };
        ray_scene.sun_density = [&](float t, float s) { return density_at(ray * t + sun * s); };
        ray_scene.phase = render::gpu::cloud_phase(dot(ray, sun));
        ray_scene.ambient = [&](float t) {
            return render::gpu::cloud_ambient({kGround, 0.0F, 0.0F}, {kSky, 0.0F, 0.0F},
                                              layer_share(ray * t))
                .x;
        };
        const Interval h = shell(eye_h, std::sin(elevation * kRad));
        const render::gpu::CloudMarch seen =
            march(static_cast<float>(h.enter), static_cast<float>(std::min(h.exit, 20000.0)),
                  std::sin(elevation * kRad));
        if (seen.transmittance < 0.02F) {
            sum += static_cast<double>(seen.light.x);
            ++opaque;
        }
    }
    ray_scene = {};
    CHECK(opaque > 30);
    return sum / opaque / ((std::sin(kSunElevation) + static_cast<double>(kSky)) / kPi);
}

// Share of the sky over southern Nevada, 200 km across, that holds cloud overhead.
double covered_share(Quality quality, double coverage) {
    constexpr int kSide = 45;
    constexpr int kSamples = 30;
    constexpr double kStepM = kThicknessM / kSamples;
    const auto offset = static_cast<float>(cover_offset(quality, coverage));
    int covered = 0;
    for (int i = 0; i < kSide * kSide; ++i) {
        const int row = i / kSide;
        const int column = i % kSide;
        const double lat = 36.1 + 1.8 * (row / (kSide - 1.0) - 0.5);
        const double lon = -115.2 + 2.2 * (column / (kSide - 1.0) - 0.5);
        double optical_depth = 0.0;
        for (int k = 0; k < kSamples; ++k) {
            const double up = (k + 0.5) * kStepM;
            const std::array<float, 3> q = noise_origin(eye_cell(sim::geo::to_ecef(
                {sim::degrees(lat), sim::degrees(lon), sim::metres(kBaseHeightM + up)})));
            const float density = layer_density(
                {q[0], q[1], q[2]}, static_cast<float>(up / kThicknessM), offset, quality);
            optical_depth += std::max(static_cast<double>(density), 0.0) * kExtinction * kStepM;
        }
        covered += optical_depth > 0.1 ? 1 : 0;
    }
    return static_cast<double>(covered) / (kSide * kSide);
}

}  // namespace

// The volume as the GPU's sampler reads it: linear between texel centres, repeating.
render::gpu::vec4 render::gpu::cloud_noise(vec3 q) {
    static const std::vector<std::uint8_t> volume = bake_noise(kNoiseSize, kNoiseSeed);
    constexpr auto n = static_cast<int>(kNoiseSize);
    std::array<int, 3> cell{};
    std::array<float, 3> part{};
    const std::array<float, 3> at{q.x, q.y, q.z};
    for (std::size_t axis = 0; axis < 3; ++axis) {
        const float texel = at[axis] * static_cast<float>(n) - 0.5F;
        const float whole = std::floor(texel);
        part[axis] = texel - whole;
        cell[axis] = static_cast<int>(whole);
    }
    std::array<float, 4> sum{};
    for (int corner = 0; corner < 8; ++corner) {
        float weight = 1.0F / 255.0F;
        std::size_t texel = 0;
        for (std::size_t axis = 3; axis-- > 0;) {
            const int upper = (corner >> axis) & 1;
            weight *= upper == 1 ? part[axis] : 1.0F - part[axis];
            texel =
                texel * kNoiseSize + static_cast<std::size_t>((((cell[axis] + upper) % n) + n) % n);
        }
        for (std::size_t c = 0; c < sum.size(); ++c) {
            sum[c] += weight * static_cast<float>(volume[texel * 4 + c]);
        }
    }
    return {sum[0], sum[1], sum[2], sum[3]};
}

float render::gpu::ray_density(float t) {
    return ray_scene.density(t);
}

float render::gpu::ray_sun_density(float t, float s) {
    return ray_scene.sun_density(t, s);
}

render::gpu::vec3 render::gpu::ray_light(float t, float density) {
    const float light = cloud_sunlight(ray_scene.phase, density, sun_optical_depth(t));
    const float all = light + (ray_scene.ambient ? ray_scene.ambient(t) : 0.0F);
    return {all, all, all};
}

VIPER_TEST("clouds: the noise bake is deterministic and depends on its seed") {
    const std::vector<std::uint8_t> a = bake_noise(16, kNoiseSeed);
    const std::vector<std::uint8_t> b = bake_noise(16, kNoiseSeed);
    CHECK(a.size() == std::size_t{16} * 16 * 16 * 4);
    CHECK(a == b);
    CHECK(a != bake_noise(16, kNoiseSeed + 1));
    // Every channel uses a good part of its range (a flat volume would be a bug).
    for (std::size_t c = 0; c < 4; ++c) {
        std::uint8_t lo = 255;
        std::uint8_t hi = 0;
        for (std::size_t i = c; i < a.size(); i += 4) {
            lo = std::min(lo, a[i]);
            hi = std::max(hi, a[i]);
        }
        CHECK(hi - lo > 80);
    }
}

VIPER_TEST("clouds: the noise volume tiles: no seam across the wrap") {
    constexpr std::uint32_t n = 32;
    const std::vector<std::uint8_t> v = bake_noise(n, kNoiseSeed);
    const auto at = [&](std::uint32_t x, std::uint32_t y, std::uint32_t z, std::size_t c) {
        return static_cast<double>(v[((static_cast<std::size_t>(z) * n + y) * n + x) * 4 + c]);
    };
    for (std::size_t c = 0; c < 4; ++c) {
        double seam = 0.0;
        double inner = 0.0;
        for (std::uint32_t z = 0; z < n; ++z) {
            for (std::uint32_t y = 0; y < n; ++y) {
                seam += std::abs(at(n - 1, y, z, c) - at(0, y, z, c));
                inner += std::abs(at(15, y, z, c) - at(16, y, z, c));
            }
        }
        // The wrap neighbours differ no more than ordinary neighbours do (with slack).
        CHECK(seam <= inner * 1.5 + 64.0);
    }
}

VIPER_TEST("clouds: the dither is a pure function of the world cell, whatever the camera") {
    const sim::Vec3 eye_a{6.0e6 + 0.25, -2.0e6 + 0.5, 1.5e6 + 0.75};
    const sim::Vec3 eye_b{eye_a.x + 13.0, eye_a.y - 7.0, eye_a.z + 5.0};
    const EyeCell ca = eye_cell(eye_a);
    const EyeCell cb = eye_cell(eye_b);
    CHECK(ca.metre[0] == 6000000 && ca.remainder[0] == 0.25F);
    for (std::uint32_t shift = 0; shift < 5; ++shift) {
        for (int i = -20; i <= 20; ++i) {
            const std::array<float, 3> rel_a{static_cast<float>(i) * 3.5F,
                                             11.0F - static_cast<float>(i),
                                             -4.25F * static_cast<float>(i)};
            // The same world point as seen from the other eye.
            const std::array<float, 3> rel_b{rel_a[0] - 13.0F, rel_a[1] + 7.0F, rel_a[2] - 5.0F};
            const float da = dither_for_sample(ca, rel_a, shift);
            CHECK(da == dither_for_sample(cb, rel_b, shift));
            CHECK(da >= 0.0F && da < 1.0F);
        }
    }
    // Eyes whose fractional parts differ: the world point is the same, so
    // the dither is. (Whole-metre offsets alone cannot catch a remainder bug.)
    const sim::Vec3 eye_c{eye_a.x + 0.375, eye_a.y - 0.625, eye_a.z + 2.25};
    const EyeCell cc = eye_cell(eye_c);
    for (uint32_t shift = 0; shift < 5; ++shift) {
        for (int i = -20; i <= 20; i += 7) {
            const std::array<float, 3> rel_a{static_cast<float>(i) * 3.5F,
                                             11.0F - static_cast<float>(i),
                                             -4.25F * static_cast<float>(i)};
            const std::array<float, 3> rel_c{rel_a[0] - 0.375F, rel_a[1] + 0.625F,
                                             rel_a[2] - 2.25F};
            CHECK(dither_for_sample(ca, rel_a, shift) == dither_for_sample(cc, rel_c, shift));
        }
    }
    // The same cell is the same value; the cells spread over 0..1 evenly enough.
    CHECK(dither_at({100, 200, 300}, 0) == dither_at({100, 200, 300}, 0));
    CHECK(dither_at({100, 200, 300}, 3) == dither_at({103, 207, 301}, 3));  // one 8 m cell
    CHECK(dither_at({-1, -1, -1}, 2) == dither_at({-4, -2, -3}, 2));        // floor, not truncation
    double sum = 0.0;
    int below = 0;
    constexpr int kCells = 16 * 16 * 16;
    for (int z = 0; z < 16; ++z) {
        for (int y = 0; y < 16; ++y) {
            for (int x = 0; x < 16; ++x) {
                const float d = dither_at({x - 8, y - 8, z - 8}, 0);
                sum += static_cast<double>(d);
                below += d < 0.5F ? 1 : 0;
            }
        }
    }
    CHECK(near(sum / kCells, 0.5, 0.03));
    CHECK(near(static_cast<double>(below) / kCells, 0.5, 0.05));
}

VIPER_TEST("clouds: the dither cell is about one march pixel wide, 1 m to 256 m") {
    CHECK(dither_shift(1000.0, 0.001) == 0);   // under a metre: the finest
    CHECK(dither_shift(20000.0, 0.001) == 4);  // 20 m: a 16 m cell
    CHECK(dither_shift(1.0e7, 0.01) == 8);     // capped at 256 m
}

VIPER_TEST("clouds: each eye's split position gives the eye back") {
    // Two eyes an interpupillary distance apart, at ECEF magnitudes: the metre
    // is exact, the float remainder good to its own rounding (under 0.1 um).
    for (const sim::Vec3 eye : {sim::Vec3{-1916234.4567, -4742512.8912, 3781004.0009},
                                sim::Vec3{-1916234.3927, -4742512.8912, 3781003.9999}}) {
        const EyeCell c = eye_cell(eye);
        const std::array<double, 3> e{eye.x, eye.y, eye.z};
        for (std::size_t i = 0; i < 3; ++i) {
            CHECK(c.remainder[i] >= 0.0F && c.remainder[i] <= 1.0F);
            CHECK(near(static_cast<double>(c.metre[i]) + static_cast<double>(c.remainder[i]), e[i],
                       1e-7));
        }
    }
}

VIPER_TEST("clouds: both eyes read the same dither at the same world point") {
    const sim::Vec3 left{-1916234.4567, -4742512.8912, 3781004.0009};
    for (const double apart : {0.064, 3.0}) {
        const sim::Vec3 right{left.x + apart, left.y - apart * 0.5, left.z + apart * 0.25};
        for (int i = 1; i <= 50; ++i) {
            // World points in the middle of their metre cell, out to 2.5 km.
            const sim::Vec3 at{-1916234.5 + 37.0 * i, -4742512.5 - 11.0 * i, 3781004.5 + 29.0 * i};
            const auto rel = [&at](const sim::Vec3& eye) {
                return std::array<float, 3>{static_cast<float>(at.x - eye.x),
                                            static_cast<float>(at.y - eye.y),
                                            static_cast<float>(at.z - eye.z)};
            };
            for (std::uint32_t shift = 0; shift < 5; ++shift) {
                CHECK(dither_for_sample(eye_cell(left), rel(left), shift) ==
                      dither_for_sample(eye_cell(right), rel(right), shift));
            }
        }
    }
}

VIPER_TEST("clouds: the noise origin is the eye's position in tiles, modulo eight tiles") {
    const sim::Vec3 eye{6.1e6, -2.3e6, 1.7e6};
    const std::array<float, 3> a = noise_origin(eye_cell(eye));
    const std::array<float, 3> b = noise_origin(eye_cell(
        {eye.x + 8.0 * kNoiseTileM, eye.y - 16.0 * kNoiseTileM, eye.z + 24.0 * kNoiseTileM}));
    for (std::size_t i = 0; i < 3; ++i) {
        CHECK(a[i] >= 0.0F && a[i] < 8.0F);
        CHECK(a[i] == b[i]);
    }
}

VIPER_TEST("clouds: the noise origin keeps every shader lookup anchored across a tile wrap") {
    // The shader reads the weather field at q * 0.125, so crossing a tile
    // boundary must not move q by a non-integer amount: with a modulo-one
    // origin the coverage field jumped by 1/8 of its period every 12 km.
    constexpr double tile = kNoiseTileM;
    const sim::Vec3 world{6.1e6, -2.3e6, 1.7e6};
    const auto fract = [](double v) { return v - std::floor(v); };
    const auto q_for = [&](const sim::Vec3& eye) {
        const std::array<float, 3> o = noise_origin(eye_cell(eye));
        return std::array<double, 3>{static_cast<double>(o[0]) + (world.x - eye.x) / tile,
                                     static_cast<double>(o[1]) + (world.y - eye.y) / tile,
                                     static_cast<double>(o[2]) + (world.z - eye.z) / tile};
    };
    // Straddling the eight-tile wrap and a one-tile boundary alike.
    for (const std::array<double, 2> pair :
         {std::array<double, 2>{7.9, 8.9}, std::array<double, 2>{0.9, 1.9}}) {
        const std::array<double, 3> qa = q_for({pair[0] * tile, 0.0, 0.0});
        const std::array<double, 3> qb = q_for({pair[1] * tile, 0.0, 0.0});
        for (std::size_t i = 0; i < 3; ++i) {
            CHECK(near(fract(qa[i]), fract(qb[i]), 2e-6));
            CHECK(near(fract(qa[i] * 0.125), fract(qb[i] * 0.125), 2e-6));
        }
    }
}

VIPER_TEST("clouds: the shell is a height band around the planet, not a plane") {
    constexpr double top = kBaseHeightM + kThicknessM;
    // Under the deck, straight up: in at the base, out at the top.
    Interval h = shell(600.0, 1.0);
    CHECK(near(h.enter, 1400.0, 0.5) && near(h.exit, 2900.0, 0.5));
    // Inside it, straight up and straight down.
    h = shell(2500.0, 1.0);
    CHECK(near(h.enter, 0.0, 0.0) && near(h.exit, 1000.0, 0.5));
    h = shell(2500.0, -1.0);
    CHECK(near(h.enter, 0.0, 0.0) && near(h.exit, 500.0, 0.5));
    // Above it, looking down: in at the top, out at the base.
    h = shell(5000.0, -1.0);
    CHECK(near(h.enter, 1500.0, 0.5) && near(h.exit, 3000.0, 0.5));
    // Never inside: above it and looking up or level.
    CHECK(!(shell(5000.0, 1.0).exit > shell(5000.0, 1.0).enter));
    CHECK(!(shell(5000.0, 0.0).exit > shell(5000.0, 0.0).enter));
    // From inside, a level ray leaves through the top at the distance the curvature
    // gives, not never; from under the deck it reaches the base the same way.
    h = shell(2500.0, 0.0);
    CHECK(near(h.exit, far_root(2500.0, 0.0, top), 1.0));
    CHECK(h.exit > 100000.0 && h.exit < 120000.0);
    CHECK(near(shell(600.0, 0.0).enter, far_root(600.0, 0.0, kBaseHeightM), 1.0));
}

VIPER_TEST("clouds: the march starts where the ray enters the layer and stays in it") {
    constexpr double top = kBaseHeightM + kThicknessM;
    constexpr double tolerance = 2.0;  // m, the shader's floats
    const auto inside = [&](double height, double slack) {
        return height > kBaseHeightM - slack && height < top + slack;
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

VIPER_TEST("clouds: coverage is the share of the sky with cloud, in both qualities") {
    for (const Quality quality : {Quality::Crude, Quality::Target}) {
        CHECK(near(covered_share(quality, 0.0), 0.0, 0.0));
        CHECK(near(covered_share(quality, 1.0), 1.0, 0.0));
        double last = 0.0;
        for (const double coverage : {0.05, 0.1, 0.25, 0.5, 0.75, 0.9, 0.95}) {
            const double share = covered_share(quality, coverage);
            CHECK(near(share, coverage, 0.05));
            CHECK(share > last);
            last = share;
        }
    }
    CHECK(near(cover_offset(Quality::Crude, -1.0), cover_offset(Quality::Crude, 0.0), 0.0));
    CHECK(near(cover_offset(Quality::Target, 2.0), cover_offset(Quality::Target, 1.0), 0.0));
}

VIPER_TEST("clouds: a clear sky is empty everywhere, not only where it was sampled") {
    // The densest noise there is, in the middle of the layer's height profile.
    std::array<std::uint8_t, 2> most{};
    const std::vector<std::uint8_t> volume = bake_noise(kNoiseSize, kNoiseSeed);
    for (std::size_t i = 0; i < volume.size(); i += 4) {
        most = {std::max(most[0], volume[i]), std::max(most[1], volume[i + 1])};
    }
    for (const Quality quality : {Quality::Crude, Quality::Target}) {
        const double cover = cover_offset(quality, 0.0) + (most[1] / 255.0 - 0.4) * 1.5;
        CHECK(most[0] / 255.0 <= (1.0 - cover) * 0.85);
    }
}

VIPER_TEST("clouds: sunlit tops are near white, sides and bases darker, none black") {
    for (const Quality quality : {Quality::Crude, Quality::Target}) {
        const double top = cloud_brightness(quality, 4600.0, -30.0, 90.0);
        const double sunlit_side = cloud_brightness(quality, 2715.0, 0.0, 180.0);
        const double side = cloud_brightness(quality, 2715.0, 0.0, 0.0);
        const double base = cloud_brightness(quality, 700.0, 40.0, 90.0);
        CHECK(near(top, 0.70, 0.05));
        CHECK(top > 1.3 * sunlit_side);
        CHECK(sunlit_side > side);
        CHECK(side > 1.5 * base);
        CHECK(base > 0.15);
    }
}

VIPER_TEST("clouds: light scattered many times needs much cloud, and fades slowly inside it") {
    using render::gpu::cloud_sunlight;
    // A cloud never denser than this is thin: it scatters a small part of what a thick one does.
    CHECK(cloud_sunlight(0.0F, 0.03F, 0.5F) < 0.1F * cloud_sunlight(0.0F, 0.6F, 0.5F));
    float last = cloud_sunlight(0.0F, 0.3F, 0.0F);
    for (int i = 1; i < 80; ++i) {
        const float tau = 0.5F * static_cast<float>(i);
        const float light = cloud_sunlight(0.0F, 0.3F, tau);
        CHECK(light < last);
        last = light;
    }
    CHECK(last > 0.02F * cloud_sunlight(0.0F, 0.3F, 0.0F));
    // The rim: towards the sun light scattered once is on top, at the edge and not deep inside.
    CHECK(cloud_sunlight(1.0F, 0.05F, 0.2F) > 5.0F * cloud_sunlight(0.05F, 0.05F, 0.2F));
    CHECK(cloud_sunlight(1.0F, 0.5F, 10.0F) < 1.01F * cloud_sunlight(0.05F, 0.5F, 10.0F));
}

VIPER_TEST("clouds: the march sees as much cloud as there is, wherever its steps fall") {
    ray_scene.sun_density = [](float, float) { return 0.0F; };
    ray_scene.phase = 0.0F;
    struct Cloud {
        float length, ramp, most;
    };
    for (const Cloud c : {Cloud{300.0F, 140.0F, 0.1F}, Cloud{400.0F, 150.0F, 0.1F},
                          Cloud{600.0F, 250.0F, 0.3F}, Cloud{3000.0F, 800.0F, 0.6F}}) {
        for (int i = 0; i < 60; ++i) {
            const float at = 100.0F + 331.0F * static_cast<float>(i);
            ray_scene.density = cloud_between(at, at + c.length, c.ramp, c.most);
            const double seen = static_cast<double>(march(0.0F, 30000.0F).transmittance);
            CHECK(near(seen, exact_transmittance(ray_scene.density, at, at + c.length), 0.04));
        }
    }
    // Nothing there: nothing seen.
    ray_scene.density = [](float) { return -0.2F; };
    CHECK(near(static_cast<double>(march(0.0F, 100000.0F).transmittance), 1.0, 0.0));
}

VIPER_TEST("clouds: a cloud keeps its brightness while the eye comes nearer") {
    // Half in the sun: a sample that wanders along the ray changes the light it finds.
    ray_scene.sun_density = [](float t, float) {
        return std::clamp((t - 5000.0F) / 500.0F, 0.0F, 0.6F);
    };
    ray_scene.phase = 0.2F;
    ray_scene.density = cloud_between(5000.0F, 7000.0F, 700.0F, 0.5F);
    std::array<double, 2> light{1.0e9, 0.0};
    std::array<double, 2> through{1.0e9, 0.0};
    for (int frame = 0; frame < 1100; ++frame) {
        const float start = 2.67F * static_cast<float>(frame);  // 200 m/s, 75 frames a second
        const render::gpu::CloudMarch seen = march(start, 30000.0F);
        const auto l = static_cast<double>(seen.light.x);
        const auto t = static_cast<double>(seen.transmittance);
        light = {std::min(light[0], l), std::max(light[1], l)};
        through = {std::min(through[0], t), std::max(through[1], t)};
    }
    CHECK(light[1] < 1.02 * light[0]);
    CHECK(through[1] - through[0] < 0.005);
}

VIPER_TEST("clouds: a thin cloud with hard edges does not come and go as the eye comes nearer") {
    // The search meets it with a step longer than it is thick, and no straight line between two
    // samples finds a hard edge: only the return to the edge does.
    ray_scene.sun_density = [](float, float) { return 0.0F; };
    ray_scene.phase = 0.1F;
    ray_scene.density = [](float t) {
        const float outside = std::max(5000.0F - t, t - 5120.0F);
        return outside < 0.0F ? 0.5F : -std::min(outside / 1200.0F + 0.05F, 1.0F);
    };
    for (int frame = 0; frame < 1500; ++frame) {
        const float start = 2.67F * static_cast<float>(frame);
        CHECK(march(start, 30000.0F).transmittance < 0.3F);  // exactly: 0.09
    }
}

VIPER_TEST("clouds: the march ends at the surface, starts at the eye and never gives up early") {
    ray_scene.sun_density = [](float, float) { return 0.0F; };
    ray_scene.phase = 0.1F;
    // The eye in cloud, with a surface at various distances: only what is in front of it.
    ray_scene.density = [](float) { return 0.2F; };
    for (const float surface : {0.8F, 20.0F, 100.0F, 300.0F}) {
        const render::gpu::CloudMarch seen = march(0.0F, surface);
        CHECK(near(static_cast<double>(seen.transmittance),
                   std::exp(-0.008 * static_cast<double>(surface)), 1e-4));
        CHECK(seen.light.x > 0.0F);
        CHECK(seen.distance > 0.0F && seen.distance < surface);
    }
    // Nearly cloud all the way, so every step is short, then cloud: too few samples to creep there.
    ray_scene.density = [](float t) { return t < 90000.0F ? -0.001F : 0.5F; };
    for (const std::uint32_t samples : {8U, 32U, kDefaultSteps}) {
        CHECK(march(0.0F, 100000.0F, 0.0, samples).transmittance < 0.05F);
    }
}

VIPER_TEST("clouds: a pixel beside a ridge or the cockpit takes the cloud its own depth sees") {
    using render::gpu::near_march_weight;
    using render::gpu::wide_march_weight;
    constexpr float sky = 1.0e7F;
    constexpr float ridge = 6000.0F;
    constexpr float cockpit = 0.8F;
    const auto none_of_four_fits = [](float stopped, float here) {
        return near_march_weight(1.0F, stopped, here) < render::gpu::MARCH_NONE_FITS;
    };
    // The march pixel holding a pixel has a bilinear weight of at least a quarter.
    for (const float here : {cockpit, 300.0F, ridge, 40000.0F, sky}) {
        CHECK(near_march_weight(0.25F, here, here) > render::gpu::MARCH_NONE_FITS);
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

VIPER_TEST("clouds: the names of the settings give the settings back") {
    for (const Quality q : {Quality::Crude, Quality::Target}) {
        CHECK(parse_quality(quality_name(q)) == q);
    }
    for (const StepOffset o : {StepOffset::World, StepOffset::Fixed, StepOffset::Off}) {
        CHECK(parse_offset(offset_name(o)) == o);
    }
    CHECK(!parse_quality("good") && !parse_offset(""));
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
