// The clouds feature's pure parts (PR 2): the noise bake, the world-anchored
// dither, the layer shell and the noise coordinates. No GPU.
#include "test_harness.hpp"

#include <viper/render/clouds.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>

using namespace viper;
using namespace viper::render::clouds;

namespace {

constexpr double kPlanet = 6360000.0;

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

}  // namespace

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
    constexpr double base = 2000.0;
    constexpr double top = 3500.0;
    // Under the deck, straight up: in at the base, out at the top.
    ShellHits h = intersect_shell(600.0, 1.0, kPlanet, base, top);
    CHECK(h.count == 1);
    CHECK(near(h.pieces[0].enter, 1400.0, 1e-3) && near(h.pieces[0].exit, 2900.0, 1e-3));
    // Inside it, straight up and straight down.
    h = intersect_shell(2500.0, 1.0, kPlanet, base, top);
    CHECK(h.count == 1 && near(h.pieces[0].enter, 0.0, 0.0) &&
          near(h.pieces[0].exit, 1000.0, 1e-3));
    h = intersect_shell(2500.0, -1.0, kPlanet, base, top);
    CHECK(h.count == 2);  // out at the base, then the far side of the planet
    CHECK(near(h.pieces[0].enter, 0.0, 0.0) && near(h.pieces[0].exit, 500.0, 1e-3));
    CHECK(h.pieces[1].enter > 1.0e7);
    // Above it, looking down: in at the top, out at the base.
    h = intersect_shell(5000.0, -1.0, kPlanet, base, top);
    CHECK(h.count == 2 && near(h.pieces[0].enter, 1500.0, 1e-3) &&
          near(h.pieces[0].exit, 3000.0, 1e-3));
    // Never enters: above and looking up or level; below the deck's own horizon cone...
    CHECK(intersect_shell(5000.0, 1.0, kPlanet, base, top).count == 0);
    CHECK(intersect_shell(5000.0, 0.0, kPlanet, base, top).count == 0);
    // ...and the horizon matters: from inside, a level ray leaves through the top
    // at the distance the curvature gives, not never.
    h = intersect_shell(2500.0, 0.0, kPlanet, base, top);
    CHECK(h.count == 1);
    CHECK(near(h.pieces[0].exit, far_root(2500.0, 0.0, top), 1e-2));
    CHECK(h.pieces[0].exit > 100000.0 && h.pieces[0].exit < 120000.0);
    // A ray from just above the base that dips just under it re-enters the
    // shell well inside kMaxRangeM (the second piece is not the far side of
    // the planet): the GLSL march covers it by marching through the hole.
    {
        const double dip = 1990.0;
        // A ray from 2200 m dipping to 1990 m: mu is negative (initially
        // downward), so the closest approach to the planet is ahead of the eye.
        const double mu = -std::sqrt(1.0 - ((kPlanet + dip) / (kPlanet + 2200.0)) *
                                               ((kPlanet + dip) / (kPlanet + 2200.0)));
        h = intersect_shell(2200.0, mu, kPlanet, base, top);
        CHECK(h.count == 2);
        CHECK(h.pieces[1].enter > 0.0 && h.pieces[1].enter < kMaxRangeM);
    }
    // From under the deck a level ray reaches it at the curvature distance too.
    h = intersect_shell(600.0, 0.0, kPlanet, base, top);
    CHECK(h.count == 1);
    CHECK(near(h.pieces[0].enter, far_root(600.0, 0.0, base), 1e-2));
    // Pieces are ordered and positive.
    for (double eye : {100.0, 1900.0, 2000.0, 2750.0, 3500.0, 9000.0}) {
        for (double mu : {-1.0, -0.2, -0.01, 0.0, 0.01, 0.2, 1.0}) {
            const ShellHits s = intersect_shell(eye, mu, kPlanet, base, top);
            double last = 0.0;
            for (int i = 0; i < s.count; ++i) {
                CHECK(s.pieces[static_cast<std::size_t>(i)].enter >= last);
                CHECK(s.pieces[static_cast<std::size_t>(i)].exit >=
                      s.pieces[static_cast<std::size_t>(i)].enter);
                last = s.pieces[static_cast<std::size_t>(i)].exit;
            }
        }
    }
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
