
#include <viper/render/clouds_weather.hpp>
#include <viper/sim/console.hpp>

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <numbers>
#include <shared.h>
#include <thread>

namespace viper::render::clouds {

namespace {

constexpr float kTile = VIPER_WEATHER_TILE_M;
constexpr int kMap = VIPER_WEATHER_MAP_SIZE;

template <typename F>
void parallel(int n, const F& f) {
    std::atomic<int> next{0};
    std::vector<std::thread> pool;
    const unsigned threads = std::clamp(std::thread::hardware_concurrency(), 1U, 16U);
    for (unsigned t = 0; t < threads; ++t) {
        pool.emplace_back([&] {
            for (int i = next++; i < n; i = next++) {
                f(i);
            }
        });
    }
    for (std::thread& t : pool) {
        t.join();
    }
}

float smoothstep(float from, float to, float x) {
    const float t = std::clamp((x - from) / (to - from), 0.0F, 1.0F);
    return t * t * (3.0F - 2.0F * t);
}

std::uint32_t mixed(std::uint32_t x) {
    x ^= x >> 16U;
    x *= 0x7feb352dU;
    x ^= x >> 15U;
    x *= 0x846ca68bU;
    return x ^ (x >> 16U);
}

// One of 256 directions, all around.
float2 direction(std::uint32_t h) {
    static const std::array<float2, 256> all = [] {
        std::array<float2, 256> d{};
        for (std::size_t i = 0; i < d.size(); ++i) {
            const float turn = static_cast<float>(i) * (2.0F * std::numbers::pi_v<float> / 256.0F);
            d[i] = {std::cos(turn), std::sin(turn)};
        }
        return d;
    }();
    return all[h >> 24U];
}

// Smooth noise about -1..1 with one bump to a cell, that repeats after `across` and `up` cells.
float noise(float x, float y, int across, int up, std::uint32_t seed) {
    const float fx = std::floor(x);
    const float fy = std::floor(y);
    const float u = x - fx;
    const float v = y - fy;
    const auto corner = [&](int dx, int dy) {
        const auto wrapped = [](float f, int d, int cells) {
            const int i = (static_cast<int>(f) + d) % cells;
            return static_cast<std::uint32_t>(i < 0 ? i + cells : i);
        };
        const std::uint32_t h =
            mixed(wrapped(fx, dx, across) + mixed(wrapped(fy, dy, up) + mixed(seed)));
        const float2 d = direction(h);
        return d.x * (u - static_cast<float>(dx)) + d.y * (v - static_cast<float>(dy));
    };
    const auto ease = [](float t) { return t * t * t * (t * (t * 6.0F - 15.0F) + 10.0F); };
    return 1.5F * std::lerp(std::lerp(corner(0, 0), corner(1, 0), ease(u)),
                            std::lerp(corner(0, 1), corner(1, 1), ease(u)), ease(v));
}

struct Layers {
    float width;  // of the largest bumps (m)
    int count;    // each half as wide as the last
    float keep;   // and this much of its height
};

// Bumps upon bumps at a place in metres, about -1..1 whatever their number, `stretch` times as long
// as wide along x.
float bumps(float x, float y, const Layers& l, float stretch, std::uint32_t seed) {
    const auto fitting = [](float width) {
        return std::max(static_cast<int>(std::lround(kTile / width)), 1);
    };
    int across = fitting(l.width * stretch);
    int up = fitting(l.width);
    float sum = 0.0F;
    float all = 0.0F;
    float high = 1.0F;
    for (int i = 0; i < l.count; ++i) {
        sum +=
            high * noise(x * static_cast<float>(across) / kTile, y * static_cast<float>(up) / kTile,
                         across, up, seed + static_cast<std::uint32_t>(i) * 101U);
        all += high * high;
        high *= l.keep;
        across *= 2;
        up *= 2;
    }
    return sum / std::sqrt(all);
}

// As noise(), over the whole repeat (`x`, `y` 0..1), with bumps that lean: over its length a row of
// them climbs by `lean` rows. The corners it is made of repeat with that lean, so there is no seam.
float leaning_noise(float x, float y, int along, int up, int lean, std::uint32_t seed) {
    const float u = x * static_cast<float>(along);
    const float v = y * static_cast<float>(up) + x * static_cast<float>(lean);
    const float fu = std::floor(u);
    const float fv = std::floor(v);
    const auto corner = [&](int du, int dv) {
        const int i = static_cast<int>(fu) + du;
        const int rounds =
            static_cast<int>(std::floor(static_cast<float>(i) / static_cast<float>(along)));
        const int j = static_cast<int>(fv) + dv - rounds * lean;
        const auto a = static_cast<std::uint32_t>(i - rounds * along);
        const auto b = static_cast<std::uint32_t>(((j % up) + up) % up);
        const std::uint32_t h = mixed(a + mixed(b + mixed(seed)));
        const float2 d = direction(h);
        return d.x * (u - fu - static_cast<float>(du)) + d.y * (v - fv - static_cast<float>(dv));
    };
    const auto ease = [](float t) { return t * t * t * (t * (t * 6.0F - 15.0F) + 10.0F); };
    const float a = ease(u - fu);
    const float b = ease(v - fv);
    return 1.5F * std::lerp(std::lerp(corner(0, 0), corner(1, 0), a),
                            std::lerp(corner(0, 1), corner(1, 1), a), b);
}

// The value that this share of `values` lies above.
float above(std::vector<float> values, float share) {
    const auto n = static_cast<std::ptrdiff_t>(values.size());
    const auto at = std::clamp<std::ptrdiff_t>(
        std::lround((1.0 - static_cast<double>(share)) * static_cast<double>(n)), 0, n - 1);
    std::nth_element(values.begin(), values.begin() + at, values.end());
    return values[static_cast<std::size_t>(at)];
}

}  // namespace

std::optional<Weather> parse_weather(std::string_view text) noexcept {
    Weather w = kScattered;
    bool first = true;
    while (!text.empty()) {
        const std::string_view item = text.substr(0, text.find(','));
        text.remove_prefix(std::min(item.size() + 1, text.size()));
        const std::size_t equals = item.find('=');
        if (equals == std::string_view::npos) {
            const std::array<const Weather*, 4> known{&kScattered, &kBroken, &kBanks, &kLayers};
            const auto* const it = std::find_if(known.begin(), known.end(),
                                                [&](const Weather* k) { return k->name == item; });
            if (!first || it == known.end()) {
                return std::nullopt;
            }
            w = **it;
            first = false;
            continue;
        }
        first = false;
        const std::string_view key = item.substr(0, equals);
        double value = 0.0;
        if (!sim::parse_double(item.substr(equals + 1), value)) {
            return std::nullopt;
        }
        const auto set = [&](float& to, double least, double most) {
            to = static_cast<float>(value);
            return value >= least && value <= most;
        };
        bool ok = false;
        if (key == "cover") {
            ok = set(w.cover, 0.0, 1.0);
        } else if (key == "size") {
            ok = set(w.size, 1000.0, 20000.0);
        } else if (key == "depth") {
            ok = set(w.depth, 200.0, 2200.0);
        } else if (key == "broken") {
            ok = set(w.broken, 0.0, 1.0);
        } else if (key == "growth") {
            ok = set(w.growth, 0.0, 1.0);
        } else if (key == "stretch") {
            ok = set(w.stretch, 1.0, 6.0);
        } else if (key == "wind") {
            ok = set(w.wind, 0.0, 15.0);
        } else if (key == "banks") {
            ok = set(w.banks, 0.0, 1.0);
        } else if (key == "levels") {
            ok = value >= 1.0 && value <= 4.0 && value == std::floor(value);
            w.levels = ok ? static_cast<int>(value) : w.levels;
        } else if (key == "seed") {
            ok = value >= 0.0 && value <= 1.0e6 && value == std::floor(value);
            w.seed = ok ? static_cast<std::uint32_t>(value) : w.seed;
        }
        if (!ok) {
            return std::nullopt;
        }
    }
    return w;
}

std::vector<float4> weather_map(const Weather& weather) {
    const std::uint32_t seed = mixed(weather.seed) & 0xffffffU;
    const float size = weather.size;
    std::vector<float4> map(std::size_t{kMap} * kMap);
    std::vector<float> low(map.size());
    std::vector<float> high(map.size());
    constexpr float kEvenedOut = 1.0F / 2.7F;  // the three together again about -1..1
    parallel(kMap, [&](int j) {
        for (int i = 0; i < kMap; ++i) {
            const float x = (static_cast<float>(i) + 0.5F) * (kTile / kMap);
            const float y = (static_cast<float>(j) + 0.5F) * (kTile / kMap);
            const auto at = static_cast<std::size_t>(j * kMap + i);
            // Bent, or the masses would be as even as the noise.
            const Layers bend{0.8F * size, 3, 0.55F};
            const float bx = x + 0.22F * size * bumps(x, y, bend, 1.0F, seed + 1000U);
            const float by = y + 0.22F * size * bumps(x, y, bend, 1.0F, seed + 2000U);
            // Regions where the air is good for clouds and others where it is not, masses in them,
            // and pieces that break off the masses.
            const float s = weather.stretch;
            low[at] =
                kEvenedOut *
                (2.5F * bumps(bx, by, {2.2F * size, 2, 0.5F}, std::sqrt(s), seed + 7000U) +
                 0.7F * bumps(bx, by, {size, 3, 0.6F}, s, seed) +
                 1.2F * weather.broken * bumps(bx, by, {0.2F * size, 5, 0.75F}, s, seed + 3000U));
            high[at] =
                bumps(bx, by, {0.6F * size, 3, 0.45F}, 1.3F * s, seed + 4000U) +
                0.5F * weather.broken * bumps(bx, by, {0.15F * size, 4, 0.7F}, s, seed + 8000U);
            map[at].y = bumps(bx, by, {0.5F * size, 3, 0.6F}, s, seed + 5000U);
            map[at].w = bumps(bx, by, {0.3F * size, 3, 0.6F}, s, seed + 6000U);
        }
    });
    const float rim = above(low, weather.cover);
    const float bank_rim = above(high, weather.banks);
    for (std::size_t i = 0; i < map.size(); ++i) {
        const float good = weather.cover > 0.0F ? low[i] - rim : -1.0F;
        const float bank = weather.banks > 0.0F ? high[i] - bank_rim : -1.0F;
        // Taller in the middle of a mass than near its rim, and not the same everywhere. Half of it
        // goes up in steps: heads beside each other stop at the same height.
        constexpr float kStep = 0.33F;
        const float even = std::clamp(0.30F + 1.5F * good + 0.55F * map[i].y, 0.15F, 1.25F);
        const float level = std::floor(even / kStep);
        const float stepped = kStep * (level + smoothstep(0.25F, 0.75F, even / kStep - level));
        const float tall = 0.5F * (even + stepped);
        const float thick = weather.depth * (0.5F + std::max(bank, 0.0F) + 0.15F * map[i].w);
        map[i] = {good, weather.depth * tall, bank, std::clamp(thick, 120.0F, 600.0F)};
    }
    return map;
}

int layer_count(const Weather& weather) noexcept {
    return 1 + (weather.banks > 0.0F ? weather.levels : 0);
}

std::vector<float4> layer_maps(const Weather& weather) {
    constexpr int kSide = VIPER_WEATHER_LAYER_MAP_SIZE;
    constexpr std::size_t kAll = std::size_t{kSide} * kSide;
    const std::uint32_t first_seed = mixed(weather.seed) & 0xffffffU;
    const int layers = layer_count(weather);
    std::vector<float4> maps(kAll * static_cast<std::size_t>(layers));
    std::vector<float> good(kAll);
    for (int layer = 0; layer < layers; ++layer) {
        const bool low = layer == 0;
        const std::uint32_t seed = first_seed + static_cast<std::uint32_t>(layer) * 10007U;
        // Across the wind and along it. The wind turns a little with height.
        const int up = std::max(static_cast<int>(std::lround(kTile / weather.size)), 2);
        const float stretch = weather.stretch * (low ? 1.0F : 2.0F);
        const int along =
            std::max(static_cast<int>(std::lround(static_cast<float>(up) / stretch)), 1);
        constexpr std::array<int, 5> kLeans{1, -1, 2, 0, -2};
        const int lean = kLeans[static_cast<std::size_t>(layer) % kLeans.size()];
        const float share = low ? weather.cover : weather.banks;
        const float thick = low ? weather.depth : 0.75F * weather.depth;
        // The high ones share the room up to the top of the field.
        const float height = low ? 0.0F
                                 : 650.0F + 1300.0F * static_cast<float>(layer - 1) /
                                                static_cast<float>(std::max(weather.levels - 1, 1));
        float4* const map = &maps[kAll * static_cast<std::size_t>(layer)];
        parallel(kSide, [&](int j) {
            for (int i = 0; i < kSide; ++i) {
                const float x0 = (static_cast<float>(i) + 0.5F) / static_cast<float>(kSide);
                const float y0 = (static_cast<float>(j) + 0.5F) / static_cast<float>(kSide);
                const float x = x0 + 0.03F * leaning_noise(x0, y0, 2, 3, 0, seed + 1U);
                const float y = y0 + 0.02F * leaning_noise(x0, y0, 2, 3, 0, seed + 2U);
                float sum = 0.45F * leaning_noise(x, y, 1, 2, 0, seed + 3U) +
                            leaning_noise(x, y, along, up, lean, seed + 4U) +
                            0.45F * leaning_noise(x, y, 2 * along, 2 * up, 2 * lean, seed + 5U);
                // What frays the edges: the smaller, the less stretched.
                float high = 0.30F * weather.broken;
                float drawn = std::max(0.7F * stretch, 2.0F);
                for (int k = 2, rows = 4 * up; k < 7; ++k, rows *= 2) {
                    const int cells = std::max(
                        static_cast<int>(std::lround(static_cast<float>(rows) / drawn)), 1);
                    sum += high * leaning_noise(x, y, cells, rows, 0,
                                                seed + 4U + static_cast<std::uint32_t>(k));
                    high *= 0.62F;
                    drawn = std::max(0.75F * drawn, 1.6F);
                }
                const auto at = static_cast<std::size_t>(j) * kSide + static_cast<std::size_t>(i);
                good[at] = sum;
                const float grows = leaning_noise(x, y, 4, 9, 0, seed + 20U) +
                                    0.5F * leaning_noise(x, y, 8, 18, 0, seed + 21U);
                const float edge = 2.06F * (std::pow(1.0F - weather.growth, 0.14F) -
                                            std::pow(weather.growth, 0.14F));
                map[at].y = (low ? 1.0F : 0.35F) * smoothstep(edge - 0.18F, edge + 0.18F, grows);
                map[at].z = height + 50.0F * leaning_noise(x0, y0, 3, 5, 0, seed + 22U);
                map[at].w = leaning_noise(x, y, 2, 5, 0, seed + 23U);
            }
        });
        const float rim = above(good, share);
        for (std::size_t at = 0; at < kAll; ++at) {
            // Level inside. Towards the edge it runs out ever more slowly: the last few hundred
            // metres are a veil.
            const float in = (good[at] - rim) / 0.45F;
            const float full = thick * (1.0F + 0.45F * map[at].w);
            map[at].x = in > 0.0F ? full * in * in / (0.55F + in * in) : 1.2F * thick * in;
        }
    }
    return maps;
}

float most_vapour(float theta, float exner, float pressure) noexcept {
    const float t = theta * exner;
    const float e = 611.2F * std::exp(17.67F * (t - 273.15F) / (t - 29.65F));
    return 622.0F * e / (pressure - 0.378F * e);
}

std::vector<float4> resting_air(const Weather& weather, float cell_m, int layers) {
    constexpr float kGround = 300.0F;  // potential temperature of the air under the clouds (K)
    constexpr float kGravityOverHeat = 9.81F / 1005.0F;
    // Just stable enough that cloud in it neither shoots up nor sinks (K per m).
    constexpr float kLapse = 5.6e-3F;
    // A lid over the tallest masses keeps their tops level; above it the banks lie.
    const float lid = VIPER_WEATHER_GROUND_M + 1.05F * weather.depth + 60.0F;
    constexpr float kLidK = 6.0F;
    constexpr float kLidM = 200.0F;
    const auto air_at = [&](float z) {
        float4 a;
        a.z = 1.0F - kGravityOverHeat * z / kGround;
        a.w = 101500.0F * std::pow(a.z, 1005.0F / 287.0F);
        a.x = kGround + kLapse * std::max(z - VIPER_WEATHER_GROUND_M, 0.0F) +
              kLidK * smoothstep(lid - 0.5F * kLidM, lid + 0.5F * kLidM, z);
        return a;
    };
    const float4 base = air_at(VIPER_WEATHER_GROUND_M);
    // Under the base all air holds what is just enough for cloud there.
    const float mixed = most_vapour(kGround, base.z, base.w);
    std::vector<float4> air(static_cast<std::size_t>(layers));
    for (std::size_t i = 0; i < air.size(); ++i) {
        const float z = (static_cast<float>(i) + 0.5F) * cell_m;
        float4 a = air_at(z);
        const float up = (z - VIPER_WEATHER_GROUND_M) / (lid - VIPER_WEATHER_GROUND_M);
        // The more moist it is, the fewer pieces the clouds break into as they mix with it.
        float humid = std::lerp(0.98F, 0.95F, std::clamp(up, 0.0F, 1.0F)) -
                      weather.growth * std::lerp(0.08F, 0.13F, std::clamp(up, 0.0F, 1.0F));
        humid = std::lerp(humid, 0.75F, smoothstep(lid - 0.5F * kLidM, lid + 0.5F * kLidM, z));
        const float holds = std::min(humid * most_vapour(a.x, a.z, a.w), mixed);
        a.y = std::lerp(
            mixed, holds,
            smoothstep(VIPER_WEATHER_GROUND_M - 100.0F, VIPER_WEATHER_GROUND_M + 150.0F, z));
        air[i] = a;
    }
    return air;
}

}  // namespace viper::render::clouds
