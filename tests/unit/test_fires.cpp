// Fires on the ground: the shape of their smoke, which the shaders run as well (fire_shape.h), how
// it rises in the wind, and the noise it billows with (fires.hpp). No GPU.
#include "test_harness.hpp"

#include <viper/render/fires.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <fire_shape.h>
#include <numbers>
#include <vector>

using namespace viper;
namespace fires = viper::render::fires;
namespace gpu = viper::render::gpu;

namespace {

float distance_to_axis(float bend, float h, float x, float z) {
    return std::hypot(x - bend * h * h, z - h);
}

// The same by looking everywhere.
float true_distance(float bend, float x, float z) {
    float least = 1.0e9F;
    for (int i = 0; i <= 40000; ++i) {
        least = std::min(least, distance_to_axis(bend, 0.1F * static_cast<float>(i), x, z));
    }
    return least;
}

constexpr std::array<float, 4> kBends{2.0e-5F, 1.0e-3F, 4.0e-3F, 0.03F};

}  // namespace

VIPER_TEST("fires: the way along the smoke's axis is as long as the parabola") {
    for (const float bend : kBends) {
        double way = 0.0;
        constexpr double kStep = 0.05;
        for (int i = 0; i < 16000; ++i) {
            const double z = kStep * (static_cast<double>(i) + 0.5);
            way += kStep * std::hypot(1.0, 2.0 * static_cast<double>(bend) * z);
        }
        CHECK(std::abs(static_cast<double>(gpu::smoke_way(bend, 800.0F)) / way - 1.0) < 1.0e-3);
    }
}

VIPER_TEST("fires: no step through clear air is so long that it misses smoke") {
    // A ray goes on by 0.85 of what it takes for the way to the smoke's outside (fire.frag).
    for (const float bend : kBends) {
        for (int up = 0; up <= 1500; up += 50) {
            for (int along = -400; along <= 1500; along += 50) {
                const auto x = static_cast<float>(along);
                const auto z = static_cast<float>(up);
                const float h = gpu::smoke_nearest(bend, x, z);
                const float found = distance_to_axis(bend, h, x, z);
                const float real = true_distance(bend, x, z);
                const float slack = 0.02F * gpu::smoke_radius(20.0F, gpu::smoke_way(bend, h));
                CHECK(0.85F * found <= real + slack);
                if (real < 300.0F) {
                    CHECK(found <= 1.03F * real + slack);
                }
            }
        }
    }
}

VIPER_TEST("fires: the boxes lie end to end and hold all of the smoke") {
    for (const double width : {10.0, 35.0}) {
        for (const double wind : {0.0, 3.0, 8.0, 20.0, 40.0}) {
            const fires::Rise rise = fires::rise(width, wind);
            const auto w = static_cast<float>(width);
            const auto bend = static_cast<float>(rise.bend);
            const auto top = static_cast<float>(rise.top);
            CHECK(std::abs(gpu::smoke_way(bend, top) / static_cast<float>(rise.way) - 1.0F) <
                  1.0e-3F);
            const fires::Boxes s = fires::boxes(width, rise);
            CHECK(std::abs(std::hypot(s.ahead, s.up) - 1.0F) < 1.0e-5F);
            for (std::size_t i = 1; i < s.boxes.size(); ++i) {
                CHECK(s.boxes[i].low.x == s.boxes[i - 1].high.x);
            }
            const auto held = [&](float x, float y, float z) {
                const float along = s.ahead * x + s.up * z;
                const float over = s.ahead * z - s.up * x;
                return std::ranges::any_of(s.boxes, [&](const fires::Boxes::Box& b) {
                    return along >= b.low.x && along <= b.high.x && y >= b.low.y && y <= b.high.y &&
                           over >= b.low.z && over <= b.high.z;
                });
            };
            for (int i = 0; i <= 500; ++i) {
                const float h = top * static_cast<float>(i) / 500.0F;
                const float way = gpu::smoke_way(bend, h);
                const float radius = 0.999F * gpu::SMOKE_ENDS * gpu::smoke_radius(w, way);
                const float leans = 2.0F * bend * h;
                const float unit = 1.0F / std::hypot(1.0F, leans);
                for (int k = 0; k < 16; ++k) {
                    const float turn =
                        static_cast<float>(k) / 16.0F * 2.0F * std::numbers::pi_v<float>;
                    const float out = radius * std::cos(turn);  // away from the ground
                    const float y = radius * std::sin(turn);
                    for (const float sway : {-gpu::SMOKE_SWAYS * way, gpu::SMOKE_SWAYS * way}) {
                        CHECK(held(bend * h * h - out * unit, y + sway, h + out * unit * leans));
                    }
                }
            }
        }
    }
}

VIPER_TEST("fires: the boxes hug the smoke") {
    // Seen from the side a leaning plume is a narrow band; one box around it is not.
    const fires::Rise rise = fires::rise(28.0, 4.0);
    const fires::Boxes s = fires::boxes(28.0, rise);
    float boxes = 0.0F;
    for (const fires::Boxes::Box& b : s.boxes) {
        boxes += (b.high.x - b.low.x) * (b.high.z - b.low.z);
    }
    const auto way = static_cast<float>(rise.way);
    const float smoke =
        way * gpu::SMOKE_ENDS * (gpu::smoke_radius(28.0F, 0.0F) + gpu::smoke_radius(28.0F, way));
    CHECK(boxes < 2.0F * smoke);
}

VIPER_TEST("fires: wind lays smoke over, heat holds it up") {
    CHECK(fires::rise(20.0, 10.0).bend > fires::rise(20.0, 5.0).bend);
    CHECK(fires::rise(40.0, 5.0).bend < fires::rise(20.0, 5.0).bend);
    CHECK(fires::rise(40.0, 5.0).way > fires::rise(20.0, 5.0).way);
    CHECK(fires::rise(20.0, 0.0).top > 0.99 * fires::rise(20.0, 0.0).way);
}

VIPER_TEST("fires: billows go on where their way starts over") {
    // After SMOKE_REPEATS_M along the axis every size of noise is back at the same place of its
    // tile: the turn's first column (2, 2, -1) / 3 times that, in tiles, is whole.
    for (int size = static_cast<int>(gpu::SMOKE_SMALLEST);
         size <= static_cast<int>(gpu::SMOKE_LARGEST); ++size) {
        const float tiles =
            gpu::SMOKE_REPEATS_M / (gpu::SMOKE_TILE * std::exp2(static_cast<float>(size)));
        CHECK(std::abs(tiles / 3.0F - std::round(tiles / 3.0F)) < 1.0e-4F);
    }
    // And the sways of the wind, once in 160 and once in 64 s.
    CHECK(std::fmod(gpu::SMOKE_SWAY_S, 160.0F) == 0.0F);
    CHECK(std::fmod(gpu::SMOKE_SWAY_S, 64.0F) == 0.0F);
}

VIPER_TEST("fires: the noise is even, repeats without a seam and is always the same") {
    const std::vector<std::uint8_t> noise = fires::bake_noise();
    constexpr std::size_t kSize = fires::kNoiseSize;
    std::size_t voxels = 0;
    for (std::uint32_t mip = 0; mip < fires::kNoiseMips; ++mip) {
        const std::size_t size = kSize >> mip;
        voxels += size * size * size;
    }
    CHECK(noise.size() == voxels);
    CHECK(noise == fires::bake_noise());
    const auto at = [&](std::size_t x, std::size_t y, std::size_t z) {
        return static_cast<int>(noise[(z * kSize + y) * kSize + x]);
    };
    double sum = 0.0;
    std::array<int, 2> range{255, 0};
    int inside = 0;  // the largest step from one voxel to the next, in the middle,
    int seam = 0;    // and from the last to the first
    for (std::size_t z = 0; z < kSize; ++z) {
        for (std::size_t y = 0; y < kSize; ++y) {
            for (std::size_t x = 0; x < kSize; ++x) {
                const int v = at(x, y, z);
                sum += v;
                range = {std::min(range[0], v), std::max(range[1], v)};
            }
            inside = std::max(inside, std::abs(at(kSize / 2 - 1, y, z) - at(kSize / 2, y, z)));
            seam = std::max(seam, std::abs(at(kSize - 1, y, z) - at(0, y, z)));
        }
    }
    CHECK(std::abs(sum / static_cast<double>(kSize * kSize * kSize) - 127.5) < 6.0);
    CHECK(range[0] < 20);
    CHECK(range[1] > 235);
    CHECK(seam < 2 * inside);
}
