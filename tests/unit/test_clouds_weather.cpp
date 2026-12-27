// What the weather's clouds start with (clouds_weather.hpp). The simulation itself runs on the GPU.
#include "test_harness.hpp"

#include <viper/render/clouds_weather.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <shared.h>
#include <vector>

using namespace viper::render;
using namespace viper::render::clouds;

namespace {

constexpr std::size_t kSide = VIPER_WEATHER_MAP_SIZE;

bool same(const std::vector<float4>& a, const std::vector<float4>& b) {
    return std::equal(a.begin(), a.end(), b.begin(), b.end(), [](const float4& p, const float4& q) {
        return p.x == q.x && p.y == q.y && p.z == q.z && p.w == q.w;
    });
}

}  // namespace

VIPER_TEST("cloud weather: a name, and numbers to change") {
    const auto broken = parse_weather("broken");
    CHECK(broken.has_value() && broken->cover == kBroken.cover);
    const auto changed = parse_weather("banks,cover=0.25,seed=7");
    CHECK(changed.has_value() && changed->cover == 0.25F && changed->seed == 7);
    CHECK(changed.has_value() && changed->size == kBanks.size);
    const auto first = parse_weather("growth=0");
    CHECK(first.has_value() && first->growth == 0.0F && first->name == kScattered.name);
    for (const char* wrong : {"storm", "broken,banks", "cover=0.5,broken", "cover=1.1",
                              "cover=", "size=10", "seed=1.5", "seed=-1", "levels=5", "colour=1"}) {
        CHECK(!parse_weather(wrong).has_value());
    }
}

VIPER_TEST("cloud weather: as much of the map is in a mass as asked for") {
    for (const Weather& named : {kScattered, kBroken, kBanks, kLayers}) {
        for (const float cover : {0.0F, 0.1F, 0.5F, 0.9F}) {
            Weather w = named;
            w.cover = cover;
            const std::vector<float4> map = weather_map(w);
            const auto in = [&](float float4::* part) {
                const auto n = std::count_if(map.begin(), map.end(),
                                             [&](const float4& m) { return m.*part > 0.0F; });
                return static_cast<float>(n) / static_cast<float>(map.size());
            };
            CHECK(std::abs(in(&float4::x) - cover) < 0.002F);
            CHECK(std::abs(in(&float4::z) - w.banks) < 0.002F);
            CHECK(std::all_of(map.begin(), map.end(), [&](const float4& m) {
                return m.y > 0.0F && m.y <= 1.3F * w.depth && m.w > 0.0F;
            }));
        }
    }
}

VIPER_TEST("cloud weather: the same map every time, another for another seed") {
    const std::vector<float4> map = weather_map(kBroken);
    CHECK(same(map, weather_map(kBroken)));
    Weather other = kBroken;
    other.seed = 2;
    CHECK(!same(map, weather_map(other)));
}

VIPER_TEST("cloud weather: the map repeats without a seam") {
    const std::vector<float4> map = weather_map(kBanks);
    const auto at = [&](std::size_t x, std::size_t y) { return map[y * kSide + x].x; };
    float inside = 0.0F;
    float seam = 0.0F;
    for (std::size_t i = 0; i < kSide; ++i) {
        for (std::size_t k = 0; k + 1 < kSide; ++k) {
            inside = std::max(
                {inside, std::abs(at(k + 1, i) - at(k, i)), std::abs(at(i, k + 1) - at(i, k))});
        }
        seam = std::max(
            {seam, std::abs(at(0, i) - at(kSide - 1, i)), std::abs(at(i, 0) - at(i, kSide - 1))});
    }
    CHECK(seam <= inside);
}

VIPER_TEST("cloud weather: air at rest lies in layers and makes no cloud by itself") {
    for (const Weather& w : {kScattered, kBroken, kBanks, kLayers}) {
        const float cell_m = VIPER_WEATHER_TILE_M / static_cast<float>(VIPER_WEATHER_CELLS);
        const std::vector<float4> air = resting_air(w, cell_m, VIPER_WEATHER_LAYERS);
        for (std::size_t i = 0; i < air.size(); ++i) {
            CHECK(i == 0 || air[i].x >= air[i - 1].x);
            CHECK(air[i].y > 0.0F);
            // The air right under the base is just about to.
            const float up = (static_cast<float>(i) + 0.5F) * cell_m - VIPER_WEATHER_GROUND_M;
            const float most = most_vapour(air[i].x, air[i].z, air[i].w);
            CHECK(air[i].y <= most * (up < 150.0F ? 1.02F : 0.99F));
        }
    }
}
