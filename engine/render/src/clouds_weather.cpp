#include <viper/render/clouds_weather.hpp>
#include <viper/sim/console.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <numbers>
#include <shared.h>

namespace viper::render::clouds {

namespace {

constexpr float kLargest = VIPER_WEATHER_TILE_M / 2.0F;
constexpr float kSmallest =
    2.0F * VIPER_WEATHER_TILE_M / static_cast<float>(VIPER_WEATHER_FIELD_SIZE);
// Eddies are as high as wide up to this width (m): where the air lies still, and where clouds grow.
constexpr float kRoundStill = 30.0F;
constexpr float kRoundGrowing = 350.0F;
// Half the depth of the lid over the low clouds, where warm dry air begins (m).
constexpr float kLidM = 125.0F;

float smoothstep(float from, float to, float x) {
    const float t = std::clamp((x - from) / (to - from), 0.0F, 1.0F);
    return t * t * (3.0F - 2.0F * t);
}

// Larger ones spread sideways, for the air resists being lifted: high as (wide)^(5/9).
float eddy_height(float wide, float round) {
    return wide > round ? round * std::pow(wide / round, 5.0F / 9.0F) : wide;
}

// How strong eddies are goes with this power of their width.
float eddy_power(const Weather& weather) {
    return std::lerp(0.65F, 0.42F, weather.broken);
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
            const std::array<const Weather*, 5> known{&kScattered, &kBroken, &kBanks, &kLayers,
                                                      &kOvercast};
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
        if (key == "base") {
            ok = set(w.base, 600.0, 6000.0);
        } else if (key == "cells") {
            ok = set(w.cells, 0.0, 1.0);
        } else if (key == "cell") {
            ok = set(w.cell, 300.0, 5000.0);
        } else if (key == "cirrus") {
            ok = set(w.cirrus, 0.0, 1.0);
        } else if (key == "cirrostratus") {
            ok = set(w.cirrostratus, 0.0, 1.0);
        } else if (key == "cirrocumulus") {
            ok = set(w.cirrocumulus, 0.0, 1.0);
        } else if (key == "cover") {
            ok = set(w.cover, 0.0, 1.0);
        } else if (key == "size") {
            ok = set(w.size, 1000.0, 20000.0);
        } else if (key == "depth") {
            ok = set(w.depth, 200.0, 2800.0);
        } else if (key == "broken") {
            ok = set(w.broken, 0.0, 1.0);
        } else if (key == "growth") {
            ok = set(w.growth, 0.0, 1.0);
        } else if (key == "stretch") {
            ok = set(w.stretch, 1.0, 6.0);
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

StillAir still_air(const Weather& weather, float up) noexcept {
    // Under the clouds the air is well mixed; it cools as it rises, until at their base it can hold
    // no more than it has. Above it gets drier, and much drier over the lid.
    const float over_lid = smoothstep(weather.depth - kLidM, weather.depth + kLidM, up);
    StillAir air;
    air.water = 8.0F - 3.3e-3F * std::clamp(up, 0.0F, weather.depth) - 3.0F * over_lid -
                0.8e-3F * std::max(up - weather.depth, 0.0F);
    air.holds =
        8.0F - 5.3e-3F * std::min(up, 0.0F) - 2.8e-3F * std::max(up, 0.0F) + 3.0F * over_lid;
    // Moist layers in which the banks lie, between the lid and the top of the field.
    if (weather.banks > 0.0F) {
        constexpr float kTop = VIPER_WEATHER_FIELD_HIGH_M - VIPER_WEATHER_FIELD_FLOOR_M - 600.0F;
        const float lowest = std::min(weather.depth + 500.0F, kTop);
        for (int i = 0; i < weather.levels; ++i) {
            const float share = weather.levels > 1
                                    ? static_cast<float>(i) / static_cast<float>(weather.levels - 1)
                                    : 0.35F;
            const float off = (up - std::lerp(lowest, kTop, share)) / 230.0F;
            air.water += 3.5F * std::exp(-off * off);
        }
    }
    air.water = std::max(air.water, 0.3F);
    return air;
}

float eddy_falloff(const Weather& weather) noexcept {
    return std::exp2(-eddy_power(weather));
}

std::vector<Eddies> eddy_sizes(const Weather& weather) {
    std::vector<Eddies> sizes;
    for (float wide = kLargest; wide > 0.99F * kSmallest; wide *= 0.5F) {
        Eddies e{};
        e.wide = wide;
        e.across = static_cast<int>(std::lround(VIPER_WEATHER_TILE_M / (0.5F * wide)));
        // The larger, the longer along the wind; small ones not at all. The rolls of a deck are as
        // long as its largest masses.
        const float from = std::lerp(400.0F, 0.4F * weather.cell, weather.cells);
        const float over_doublings = std::lerp(4.0F, 1.0F, weather.cells);
        const float drawn = std::pow(
            weather.stretch, std::clamp(std::log2(wide / from) / over_doublings, 0.0F, 1.0F));
        e.along = std::max(static_cast<int>(std::lround(static_cast<float>(e.across) / drawn)), 2);
        e.drawn = static_cast<float>(e.across) / static_cast<float>(e.along);
        e.flat = eddy_height(wide, kRoundStill);
        e.tall = eddy_height(wide, kRoundGrowing);
        e.low = -VIPER_WEATHER_AIR_LOW_M;
        e.high = VIPER_WEATHER_AIR_HIGH_M;
        e.layers = static_cast<int>(std::lround((e.high - e.low) / (0.5F * e.flat)));
        // The strongest make the largest masses; still larger ones get weaker again.
        const float over = wide / weather.size;
        e.strength = over < 1.0F ? std::pow(over, eddy_power(weather)) : 1.0F / over;
        // A closed deck cools at its top and turns over: eddies as wide as that takes are stronger,
        // and the smaller ones that they break up into with them.
        const float off = std::log2(wide / weather.cell);
        const float turned =
            weather.cells * (off > 0.0F ? std::exp(-0.9F * off * off) : std::exp2(0.75F * off));
        e.strength *= std::lerp(1.0F, 0.55F, weather.cells);
        e.strength += 1.7F * std::pow(weather.cell / weather.size, eddy_power(weather)) * turned;
        // Still air lies in layers, which hold small eddies down: flat cloud stays smooth, and only
        // where clouds grow are their rims torn.
        e.still = std::lerp(std::lerp(0.3F, 0.9F, weather.broken), 1.0F,
                            smoothstep(300.0F, 2500.0F, wide));
        e.still = std::lerp(e.still, 1.0F, off > 0.0F ? turned : 0.8F * weather.cells);
        sizes.push_back(e);
    }
    Eddies& last = sizes.back();
    constexpr float kLayerM =
        VIPER_WEATHER_FIELD_HIGH_M / static_cast<float>(VIPER_WEATHER_FIELD_LAYERS);
    last.layers = VIPER_WEATHER_FIELD_LAYERS + 2 * VIPER_WEATHER_MARGIN;
    last.low = -VIPER_WEATHER_FIELD_FLOOR_M - VIPER_WEATHER_MARGIN * kLayerM;
    last.high = last.low + static_cast<float>(last.layers) * kLayerM;
    last.flat = std::max(last.flat, 2.0F * kLayerM);
    last.tall = std::max(last.tall, 2.0F * kLayerM);
    return sizes;
}

std::vector<float4> eddy_air(const Weather& weather, const Eddies& eddies) {
    // The largest eddies turn over air this deep. How much the water at rest differs between its
    // upper and its lower half is what they, and through them all others, have to stir.
    const float deep = eddy_height(kLargest, kRoundStill);
    constexpr float kStirred = 0.25518F;  // haar_to_mhat in STEAM's constants.py
    constexpr int kLooks = 16;
    std::vector<float4> air(static_cast<std::size_t>(eddies.layers));
    for (std::size_t i = 0; i < air.size(); ++i) {
        const float up = eddies.low + (static_cast<float>(i) + 0.5F) * eddies.layer_m();
        float differs = 0.0F;
        for (int k = 0; k < kLooks; ++k) {
            const float way = 0.5F * deep * (static_cast<float>(k) + 0.5F) / kLooks;
            differs +=
                (still_air(weather, up + way).water - still_air(weather, up - way).water) / kLooks;
        }
        const StillAir here = still_air(weather, up);
        air[i] = {kStirred * std::abs(differs) * eddies.strength, here.water, here.holds, 0.0F};
    }
    return air;
}

std::array<Veil, 3> veils(const Weather& weather) noexcept {
    return {{{.cover = weather.cirrus,
              .height = 9600.0F,
              .thick = 900.0F,
              .deep = 0.9F,
              .halo = 0.02F,
              .bend = 1.0F,
              .trail_m = 11000.0F,
              .hook = 0.8F,
              .head = 0.10F,
              .gain = 2.6F},
             {.cover = weather.cirrostratus,
              .height = 8200.0F,
              .thick = 1400.0F,
              .deep = 1.3F,
              .halo = 0.30F,
              .bend = 0.7F,
              .trail_m = 22000.0F,
              .hook = 0.15F,
              .head = 0.0F,
              .gain = 0.9F},
             {.cover = weather.cirrocumulus,
              .height = 7400.0F,
              .thick = 250.0F,
              .deep = 0.8F,
              .halo = 0.0F,
              .bend = 0.6F,
              .trail_m = 0.0F,
              .hook = 0.0F,
              .head = 0.0F,
              .gain = 1.0F}}};
}

float eddy_middle(float layer_m, float high) noexcept {
    constexpr float kPi = std::numbers::pi_v<float>;
    const int reach = static_cast<int>(std::ceil(high / layer_m));
    float squares = 0.0F;
    float all = 0.0F;
    for (int k = -reach; k <= reach; ++k) {
        const float up = kPi * static_cast<float>(k) * layer_m / high;
        for (int i = -2; i <= 2; ++i) {
            for (int j = -2; j <= 2; ++j) {
                const float square =
                    up * up + 0.25F * kPi * kPi * static_cast<float>(i * i + j * j);
                squares += square * std::exp(-0.5F * square);
                all += std::exp(-0.5F * square);
            }
        }
    }
    return squares / all;
}

float dryness(std::vector<float> wettest, float share) {
    const auto n = static_cast<std::ptrdiff_t>(wettest.size());
    const auto at = std::clamp<std::ptrdiff_t>(
        std::lround((1.0 - static_cast<double>(share)) * static_cast<double>(n)), 0, n - 1);
    std::nth_element(wettest.begin(), wettest.begin() + at, wettest.end());
    return wettest[static_cast<std::size_t>(at)];
}

}  // namespace viper::render::clouds
