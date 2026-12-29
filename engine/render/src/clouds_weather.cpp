#include <viper/render/clouds_weather.hpp>
#include <viper/sim/console.hpp>

#include <algorithm>
#include <array>
#include <clouds_boxes.h>
#include <cmath>
#include <format>
#include <numbers>
#include <shared.h>
#include <type_traits>
#include <variant>

namespace viper::render::clouds {

namespace {

constexpr float kLargest = VIPER_WEATHER_TILE_M / 2.0F;
// Eddies are as high as wide up to this width (m): where the air lies still, and where clouds grow.
constexpr float kRoundStill = 30.0F;
constexpr float kRoundGrowing = 350.0F;
// Air under the upper storey, in which the lowest parts of its sheets hang (m).
float under_storey(const Weather& weather) {
    return weather.upper == Upper::Sheets ? 450.0F : 200.0F;
}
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

// How strong eddies of a width are, and how much of that is left in still air, in one storey.
struct Stir {
    float strength;
    float still;
};
Stir stir(const Weather& weather, float wide, float cells, float cell) {
    // The strongest make the largest masses; still larger ones get weaker again.
    const float over = wide / weather.size;
    Stir s{};
    s.strength = over < 1.0F ? std::pow(over, eddy_power(weather)) : 1.0F / over;
    // A closed deck cools at its top and turns over: eddies as wide as that takes are stronger, and
    // the smaller ones that they break up into with them.
    const float off = std::log2(wide / cell);
    const float turned =
        cells * (off > 0.0F ? std::exp(-0.9F * off * off) : std::exp2(0.75F * off));
    s.strength *= std::lerp(1.0F, 0.32F, cells);
    s.strength += 1.7F * std::pow(cell / weather.size, eddy_power(weather)) * turned;
    // Still air lies in layers, which hold small eddies down: flat cloud stays smooth, and only
    // where clouds grow are their rims torn.
    s.still =
        std::lerp(std::lerp(0.3F, 0.9F, weather.broken), 1.0F, smoothstep(300.0F, 2500.0F, wide));
    s.still = std::lerp(s.still, 1.0F, off > 0.0F ? turned : 0.8F * cells);
    return s;
}

}  // namespace

float AirBox::voxel_m() const noexcept {
    return VIPER_WEATHER_TILE_M / static_cast<float>(across);
}

AirBox air_box(const Weather& weather) noexcept {
    constexpr float kEdge = 200.0F;  // clear air on both sides of the split
    AirBox box{2048, 128, 3200.0F, 1.0e6F, 0.0F, 1.0e6F};
    const bool storeys = weather.high > 0.0F && weather.banks > 0.0F;
    if (weather.storms > 0 ||
        weather.depth + (storeys ? weather.bank_depth : 0.0F) > (storeys ? 2150.0F : 2800.0F)) {
        box = {1024, 256, 11520.0F, 1.0e6F, 0.0F, 1.0e6F};  // as many voxels, twice as wide
    }
    if (weather.storms == 1) {
        box.split = 2.0e6F;  // WEATHER_LONE
        box.gap = 1.75F * weather.depth;
    } else if (storeys) {
        // Room for what the rolls and swells of the lower deck reach over its lid.
        box.split = weather.depth + 150.0F + kEdge + 1.2F * weather.rolls +
                    0.7F * weather.cells * weather.depth;
        box.gap = std::max(weather.high - weather.base - box.split - under_storey(weather), 0.0F);
        box.ends = box.split + under_storey(weather) + 1.15F * weather.bank_depth;
    }
    box.across /= static_cast<int>(weather.coarse);
    box.layers /= static_cast<int>(weather.coarse);
    return box;
}

float places_wide(const Weather& weather) noexcept {
    return weather.around ? VIPER_AROUND_M : VIPER_WEATHER_TILE_M;
}

namespace {

// Before a front, from west to east: cumulus of fair weather, more and more of them, a sheet that
// closes, and rain. `share`: how far it has come, over all of the map.
std::vector<Place> before_a_front(const Weather& weather) {
    std::vector<Place> all;
    all.reserve(static_cast<std::size_t>(kPlaces) * kPlaces);
    constexpr float kTurn = 2.0F * std::numbers::pi_v<float>;
    for (int j = 0; j < kPlaces; ++j) {
        for (int i = 0; i < kPlaces; ++i) {
            const float x = (static_cast<float>(i) + 0.5F) / static_cast<float>(kPlaces);
            const float y = (static_cast<float>(j) + 0.5F) / static_cast<float>(kPlaces);
            const float bend = 0.02F * std::sin(kTurn * (2.0F * y + 0.1F)) +
                               0.01F * std::sin(kTurn * (5.0F * y + 0.4F));
            // It ends some 160 km behind its middle.
            const float m = std::clamp(
                0.5F - 0.95F * std::cos(kTurn * (x + bend)) + 2.9F * (weather.closing - 0.5F), 0.0F,
                1.6F);
            const float closed = std::min(m, 1.0F);
            const float wet = smoothstep(1.05F, 1.45F, m);
            all.push_back(
                {.heaps = std::lerp(0.18F, 0.55F, smoothstep(0.0F, 0.5F, closed)) *
                          (1.0F - smoothstep(0.62F, 0.88F, closed)),
                 .tall = std::lerp(weather.heap_tall, 0.5F, smoothstep(0.1F, 0.7F, closed)),
                 .closed = closed,
                 .base =
                     std::lerp(2300.0F, 900.0F, smoothstep(0.05F, 0.95F, closed)) - 250.0F * wet,
                 .deep = std::lerp(420.0F, 2800.0F, wet),
                 .sight = std::lerp(std::lerp(weather.sight, 22.0F, smoothstep(0.5F, 1.0F, closed)),
                                    9.0F, wet),
                 .veil = smoothstep(0.02F, 0.3F, closed),
                 .lid = 9.0F * smoothstep(0.45F, 1.0F, closed)});
        }
    }
    return all;
}

}  // namespace

std::vector<Place> places(const Weather& weather) {
    if (weather.around) {
        return before_a_front(weather);
    }
    std::vector<Place> all;
    all.reserve(static_cast<std::size_t>(kPlaces) * kPlaces);
    constexpr float kTurn = 2.0F * std::numbers::pi_v<float>;
    for (int j = 0; j < kPlaces; ++j) {
        for (int i = 0; i < kPlaces; ++i) {
            const float x = (static_cast<float>(i) + 0.5F) / static_cast<float>(kPlaces);
            const float y = (static_cast<float>(j) + 0.5F) / static_cast<float>(kPlaces);
            // Its edge is no straight line.
            const float bend = 0.045F * std::sin(kTurn * (2.0F * y + 0.1F)) +
                               0.022F * std::sin(kTurn * (5.0F * y + x + 0.4F));
            const float m = std::clamp(
                0.5F - 0.5F * std::cos(kTurn * (x + bend)) + 2.2F * (weather.closing - 0.5F), 0.0F,
                1.0F);
            // Cumulus come closer together and get flatter; where the sheet has closed there are
            // none.
            const float heaps = std::lerp(0.30F, 0.60F, smoothstep(0.05F, 0.55F, m)) *
                                (1.0F - smoothstep(0.62F, 0.88F, m));
            const float tall = std::lerp(weather.heap_tall, 0.4F, smoothstep(0.1F, 0.7F, m));
            all.push_back({.heaps = heaps,
                           .tall = tall,
                           .closed = m,
                           .base = 600.0F * (1.0F - smoothstep(0.05F, 0.85F, m))});
        }
    }
    return all;
}

float upper_base(const Weather& weather) noexcept {
    return air_box(weather).split + under_storey(weather);
}

float lid_over(const Weather& weather) noexcept {
    return weather.high > 0.0F && weather.banks >= 1.0F
               ? weather.high - weather.base + 0.5F * weather.bank_depth
               : 0.0F;
}

namespace {

// What can be changed by name, and from where to where.
struct Key {
    std::string_view name;
    double least;
    double most;
    std::variant<float Weather::*, int Weather::*, std::uint32_t Weather::*, bool Weather::*,
                 Upper Weather::*>
        member;
    bool or_none = false;  // 0 as well
};
constexpr std::array kKeys{Key{"base", 600.0, 6000.0, &Weather::base},
                           Key{"cover", 0.0, 1.0, &Weather::cover},
                           Key{"size", 1000.0, 20000.0, &Weather::size},
                           Key{"depth", 200.0, 9000.0, &Weather::depth},
                           Key{"broken", 0.0, 1.0, &Weather::broken},
                           Key{"growth", 0.0, 1.0, &Weather::growth},
                           Key{"stretch", 1.0, 6.0, &Weather::stretch},
                           Key{"heap", 0.0, 8000.0, &Weather::heap},
                           Key{"heap-tall", 0.3, 4.0, &Weather::heap_tall},
                           Key{"rows", 0.0, 10000.0, &Weather::rows},
                           Key{"crowded", 0.0, 1.0, &Weather::crowded},
                           Key{"cells", 0.0, 1.0, &Weather::cells},
                           Key{"cell", 300.0, 5000.0, &Weather::cell},
                           Key{"rolls", 0.0, 600.0, &Weather::rolls},
                           Key{"roll-long", 1.0, 8.0, &Weather::roll_long},
                           Key{"banks", 0.0, 1.0, &Weather::banks},
                           Key{"high", 0.0, 9000.0, &Weather::high},
                           Key{"bank-depth", 100.0, 6000.0, &Weather::bank_depth},
                           Key{"bank-deep", 0.0, 400.0, &Weather::bank_deep},
                           Key{"bank-folds", 0.0, 0.65, &Weather::bank_folds},
                           Key{"upper", 0.0, 3.0, &Weather::upper},
                           Key{"bank-cell", 100.0, 5000.0, &Weather::bank_cell},
                           Key{"storms", 0.0, 8.0, &Weather::storms},
                           Key{"storm-top", 4000.0, 10600.0, &Weather::storm_top},
                           Key{"levels", 1.0, 4.0, &Weather::levels},
                           Key{"cirrus", 0.0, 1.0, &Weather::cirrus},
                           Key{"cirrostratus", 0.0, 1.0, &Weather::cirrostratus},
                           Key{"cirrocumulus", 0.0, 1.0, &Weather::cirrocumulus},
                           Key{"soft", 0.0, 10.0, &Weather::soft},
                           Key{"wisps", 0.0, 1.0, &Weather::wisps},
                           Key{"glows", 0.0, 1.0, &Weather::glows},
                           Key{"sight", 1.0, 300.0, &Weather::sight, true},
                           Key{"reach", 20.0, static_cast<double>(kFarthestReach), &Weather::reach},
                           Key{"seed", 0.0, 1.0e6, &Weather::seed},
                           Key{"closing", 0.0, 1.0, &Weather::closing},
                           Key{"around", 0.0, 1.0, &Weather::around},
                           Key{"coarse", 1.0, 4.0, &Weather::coarse}};

template <typename T>
bool set_number(Weather& w, T Weather::* member, double value) noexcept {
    w.*member = static_cast<T>(value);
    if constexpr (std::is_same_v<T, float>) {
        return true;
    } else {
        return value == std::floor(value);
    }
}

const Weather* find_weather(std::string_view name) noexcept {
    const auto it = std::find_if(kWeathers.begin(), kWeathers.end(),
                                 [&](const Weather* k) { return k->name == name; });
    return it != kWeathers.end() ? *it : nullptr;
}

}  // namespace

std::optional<Weather> parse_weather(std::string_view text) {
    Weather w = kScattered;
    bool first = true;
    while (!text.empty()) {
        const std::string_view item = text.substr(0, text.find(','));
        text.remove_prefix(std::min(item.size() + 1, text.size()));
        const std::size_t equals = item.find('=');
        if (equals == std::string_view::npos) {
            const Weather* const named = first ? find_weather(item) : nullptr;
            if (named == nullptr) {
                return std::nullopt;
            }
            w = *named;
            first = false;
            continue;
        }
        first = false;
        const auto key = std::find_if(kKeys.begin(), kKeys.end(), [&](const Key& k) {
            return k.name == item.substr(0, equals);
        });
        double value = 0.0;
        if (key == kKeys.end() || !sim::parse_double(item.substr(equals + 1), value)) {
            return std::nullopt;
        }
        const bool within =
            (value >= key->least && value <= key->most) || (key->or_none && value == 0.0);
        if (!within ||
            !std::visit([&](auto member) { return set_number(w, member, value); }, key->member)) {
            return std::nullopt;
        }
    }
    return w;
}

std::string weather_text(const Weather& weather) {
    const Weather* const named = find_weather(weather.name);
    const Weather& like = named != nullptr ? *named : kScattered;
    std::string text{like.name};
    for (const Key& key : kKeys) {
        std::visit(
            [&](auto member) {
                if (weather.*member == like.*member) {
                    return;
                }
                if constexpr (std::is_same_v<decltype(member), float Weather::*>) {
                    text += std::format(",{}={}", key.name, weather.*member);
                } else {
                    text += std::format(",{}={}", key.name, static_cast<int>(weather.*member));
                }
            },
            key.member);
    }
    return text;
}

StillAir still_air(const Weather& weather, float up) noexcept {
    // Under the clouds the air is well mixed; it cools as it rises, until at their base it can hold
    // no more than it has. Above it gets drier, and much drier over the lid.
    const float over_lid = smoothstep(weather.depth - kLidM, weather.depth + kLidM, up);
    StillAir air;
    if (weather.heap > 0.0F || weather.crowded) {
        // Heaps bring their own water. The eddies only make their surface, at every height alike.
        air.water = 20.0F - 2.0e-3F * up;
        air.holds = air.water + 9.0F;
        return air;
    }
    air.water = 8.0F - 3.3e-3F * std::clamp(up, 0.0F, weather.depth) - 3.0F * over_lid -
                0.8e-3F * std::max(up - weather.depth, 0.0F);
    air.holds =
        8.0F - 5.3e-3F * std::min(up, 0.0F) - 2.8e-3F * std::max(up, 0.0F) + 3.0F * over_lid;
    // Moist layers in which the banks lie, between the lid and the top of the field.
    const AirBox box = air_box(weather);
    if (box.split < box.high && up > box.split - 100.0F) {
        // The upper storey: as deep as asked for, or that in thinner layers one above the other.
        air.water = air.holds - 3.0F;
        const auto levels = static_cast<float>(weather.levels);
        const float each = weather.bank_depth / (levels + 0.6F * (levels - 1.0F));
        for (int i = 0; i < weather.levels; ++i) {
            const float middle =
                box.split + under_storey(weather) + each * (0.5F + 1.6F * static_cast<float>(i));
            const float off = (up - middle) / (0.62F * each);
            air.water += 3.5F * std::exp(-off * off * off * off);
        }
    } else if (weather.banks > 0.0F && weather.high <= 0.0F) {
        constexpr float kTop = 2500.0F;
        const float lowest = std::min(weather.depth + 500.0F, kTop);
        for (int i = 0; i < weather.levels; ++i) {
            const float share = weather.levels > 1
                                    ? static_cast<float>(i) / static_cast<float>(weather.levels - 1)
                                    : 0.35F;
            const float off = (up - std::lerp(lowest, kTop, share)) / 230.0F;
            air.water += 3.5F * std::exp(-off * off);
        }
    }
    if (box.high > 4000.0F) {
        // High up the air can hold less than nothing by the line above, and is taken to have at
        // least a little: that would be cloud. Only the difference counts, so both are kept well
        // above that.
        constexpr float kEnough = 60.0F;
        air.water += kEnough;
        air.holds += kEnough;
    }
    air.water = std::max(air.water, 0.3F);
    return air;
}

float eddy_falloff(const Weather& weather) noexcept {
    return std::exp2(-eddy_power(weather));
}

std::vector<Eddies> eddy_sizes(const Weather& weather) {
    std::vector<Eddies> sizes;
    const AirBox box = air_box(weather);
    float wide = kLargest;
    while (wide > 1.98F * box.voxel_m()) {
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
        e.tall =
            eddy_height(wide, weather.heap > 0.0F || weather.crowded ? 1300.0F : kRoundGrowing);
        e.low = -VIPER_WEATHER_AIR_LOW_M;
        e.high = box.high - VIPER_WEATHER_FIELD_FLOOR_M + VIPER_WEATHER_AIR_OVER_M;
        e.layers = static_cast<int>(std::lround((e.high - e.low) / (0.5F * e.flat)));
        const Stir low = stir(weather, wide, weather.cells, weather.cell);
        const Stir high = stir(weather, wide, 0.0F, weather.cell);
        e.strength = {low.strength, high.strength};
        e.still = {low.still, high.still};
        sizes.push_back(e);
        wide *= 0.5F;
    }
    Eddies& last = sizes.back();
    last.layers = box.layers + 2 * VIPER_WEATHER_MARGIN;
    last.low = -VIPER_WEATHER_FIELD_FLOOR_M - VIPER_WEATHER_MARGIN * box.layer_m();
    last.high = last.low + static_cast<float>(last.layers) * box.layer_m();
    last.flat = std::max(last.flat, 2.0F * box.layer_m());
    last.tall = std::max(last.tall, 2.0F * box.layer_m());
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
        const bool upper = up > weather.depth + 200.0F;
        air[i] = {kStirred * std::abs(differs) * eddies.strength.at(upper ? 1 : 0), here.water,
                  here.holds, eddies.still.at(upper ? 1 : 0)};
    }
    return air;
}

LightLeft light_left(const Weather& weather, float sun_height) noexcept {
    // What droplets have scattered many times gets through as 1 / (1 + 0.24 tau) of light that
    // comes aslant, for which cloud is about half as deep as for a view
    // (shaders/clouds_weather_march.glsl).
    const auto left = [sun_height](float cover, float deep) {
        const float tau = 0.475F * deep / std::max(sun_height, 0.25F);
        return 1.0F - cover * (1.0F - 1.0F / (1.0F + 0.24F * tau));
    };
    // Water as in shaders/clouds_weather_store.comp: 0.15 g/kg and 1.8 more for each km up, in a
    // deck only in its last 420 m, and in one that rains 1.4 all through. 0.2 of extinction for a
    // g/kg, and clouds are not that deep everywhere.
    const bool deck = weather.rolls > 0.0F;
    const float wet = deck ? std::min(weather.depth, 420.0F) : weather.depth;
    const float least = deck && weather.depth > 1500.0F ? 1.4F : 0.15F;
    const float deep = 0.5F * 0.20F * (least * weather.depth + 0.9e-3F * wet * wet);
    const float low = left(weather.cover, deep);
    const bool storeys = weather.high > 0.0F && weather.banks > 0.0F;
    // Most of the light comes through where a sheet is thin.
    const float sheet = weather.bank_deep * (1.0F - 1.44F * weather.bank_folds);
    const float high = storeys ? left(weather.banks, sheet > 0.0F ? sheet : 20.0F) : 1.0F;
    // Between two closed decks light goes to and fro: each sends back what it does not let through.
    const bool closed = storeys && weather.banks >= 1.0F && weather.cover >= 1.0F;
    const float again = closed ? 1.0F / (1.0F - (1.0F - high) * (1.0F - low)) : 1.0F;
    return {low, high, again};
}

Air air_around(const Weather& weather, const LightLeft& left, float eye) noexcept {
    // Something dark is lost against the horizon where 2 % of the contrast is left.
    constexpr float kLost = 3.912F;
    const bool storeys = weather.high > 0.0F && weather.banks > 0.0F;
    const float low_top = weather.base + weather.depth;
    // Mist fills the air that is stirred from the ground: up to the clouds, thinner and thinner up
    // to their tops, or a little way into a closed deck.
    const bool valleys = field_with_valleys(weather);
    const bool closed = weather.cover >= 1.0F && !valleys;
    const float ends = weather.base + std::min(weather.depth, closed ? 500.0F : 2000.0F);
    // Clear air takes light from what is far away, too, on average so much of it over a km.
    constexpr float kClearAir = 0.018F;
    float mist = weather.sight > 0.0F ? std::max(kLost / weather.sight - kClearAir, 0.0F) : 0.0F;
    float low = 1.0F - left.under_low;
    float high = 1.0F - left.under_high;
    // From above closed cloud nothing is seen of what lies under it. The haze volume is too coarse
    // to know that, and would lay some of it before the cloud's top.
    if (closed) {
        const float under =
            1.0F - smoothstep(weather.base + 0.4F * weather.depth, low_top + 50.0F, eye);
        low *= under;
        mist *= under;
    }
    if (storeys && weather.banks >= 1.0F) {
        const float under = 1.0F - smoothstep(weather.high + 0.4F * weather.bank_depth,
                                              weather.high + weather.bank_depth, eye);
        low *= under;
        high *= under;
        mist *= under;
    }
    // In a field of congestus it fills the valleys.
    const float full = valleys ? weather.base + 0.30F * weather.depth : 0.8F * weather.base;
    const float gone = valleys ? weather.base + 0.90F * weather.depth : ends;
    const float below = closed && eye < weather.base ? 2.0F : 1.0F;
    return {{mist, 1.0e-3F * full, 1.0e-3F * gone, below}, {low, weather.base, low_top, high}};
}

std::array<Veil, 3> veils(const Weather& weather) noexcept {
    return {{{.cover = weather.cirrus,
              .height = 9600.0F,
              .thick = 900.0F,
              .deep = 0.9F,

              .bend = 1.0F,
              .trail_m = 11000.0F,
              .hook = 0.8F,
              .head = 0.10F,
              .gain = 2.6F},
             {.cover = weather.cirrostratus,
              .height = 8200.0F,
              .thick = 1400.0F,
              .deep = 1.3F,

              .bend = 0.7F,
              .trail_m = 22000.0F,
              .hook = 0.15F,
              .head = 0.0F,
              .gain = 0.9F},
             {.cover = weather.cirrocumulus,
              .height = 7400.0F,
              .thick = 250.0F,
              .deep = 0.8F,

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

Place between(const Place& a, const Place& b, float part) noexcept {
    const auto mix = [part](float u, float v) { return u + (v - u) * part; };
    return {
        mix(a.heaps, b.heaps),       mix(a.tall, b.tall),         mix(a.closed, b.closed),
        mix(a.base, b.base),         mix(a.deep, b.deep),         mix(a.sight, b.sight),
        mix(a.veil, b.veil),         mix(a.lid, b.lid),           mix(a.mid_closed, b.mid_closed),
        mix(a.mid_base, b.mid_base), mix(a.mid_deep, b.mid_deep), mix(a.banks, b.banks)};
}

Place place_at(std::span<const Place> places, float wide, float x, float y) noexcept {
    const auto cell = [wide](float metres, float& part) {
        const float at = metres * (static_cast<float>(kPlaces) / wide) - 0.5F;
        part = at - std::floor(at);
        return static_cast<int>(std::floor(at));
    };
    float fx = 0.0F;
    float fy = 0.0F;
    const int i = cell(x, fx);
    const int j = cell(y, fy);
    const auto look = [&](int di, int dj) -> const Place& {
        const auto wrapped = [](int v) { return static_cast<std::size_t>(v & (kPlaces - 1)); };
        return places[wrapped(j + dj) * kPlaces + wrapped(i + di)];
    };

    return between(between(look(0, 0), look(1, 0), fx), between(look(0, 1), look(1, 1), fx), fy);
}

std::array<float, 2> cloudy(const Weather& weather, const Place& place) noexcept {
    // As in clouds_boxes_store.comp. A cumulus of the largest size is 0.48 times 0.46 of `heap`
    // wide at most.
    const float cumulus =
        std::min(0.2208F * weather.heap * (0.8F + 1.9F * place.tall), 1.5F * weather.depth);
    const float sheet = place.closed > 0.2F || place.banks > 0.0F ? place.deep + 200.0F : 0.0F;
    const float uneven = gpu::box_uneven(place.base);
    std::array<float, 2> range{
        place.base - 250.0F - VIPER_BOX_UNEVEN_DOWN * uneven,
        place.base + std::max(cumulus, sheet) + 300.0F + VIPER_BOX_UNEVEN_UP * uneven};
    if (place.mid_closed > 0.2F) {
        const bool low = place.heaps > 0.0F || place.closed > 0.2F || place.banks > 0.0F;
        range[0] = low ? std::min(range[0], place.mid_base - 250.0F) : place.mid_base - 250.0F;
        range[1] = std::max(low ? range[1] : 0.0F, place.mid_base + place.mid_deep + 350.0F);
    }
    return range;
}

namespace {

// Measured in pictures of places that are all alike (0.8 for Place::tall).
struct Cover {
    float number;  // Place::heaps, or Place::closed
    float share;   // of the sky
};
constexpr std::array<Cover, 6> kHeapsCover{{{0.0F, 0.0F},
                                            {0.1F, 0.027F},
                                            {0.3F, 0.083F},
                                            {0.5F, 0.147F},
                                            {0.7F, 0.234F},
                                            {0.95F, 0.394F}}};
constexpr std::array<Cover, 11> kSheetCover{{{0.0F, 0.0F},
                                             {0.30F, 0.006F},
                                             {0.45F, 0.076F},
                                             {0.50F, 0.212F},
                                             {0.53F, 0.334F},
                                             {0.56F, 0.474F},
                                             {0.60F, 0.659F},
                                             {0.65F, 0.830F},
                                             {0.70F, 0.914F},
                                             {0.80F, 0.956F},
                                             {1.0F, 1.0F}}};

float between(std::span<const Cover> measured, float x, float Cover::* from, float Cover::* to) {
    for (std::size_t i = 1; i < measured.size(); ++i) {
        const Cover& a = measured[i - 1];
        const Cover& b = measured[i];
        if (x <= b.*from) {
            const float part = std::max(x - a.*from, 0.0F) / (b.*from - a.*from);
            return std::lerp(a.*to, b.*to, part);
        }
    }
    return measured.back().*to;
}

}  // namespace

float covered_by_heaps(float heaps) noexcept {
    return between(kHeapsCover, heaps, &Cover::number, &Cover::share);
}
float covered_by_sheet(float closed) noexcept {
    return between(kSheetCover, closed, &Cover::number, &Cover::share);
}
float heaps_that_cover(float share) noexcept {
    return between(kHeapsCover, share, &Cover::share, &Cover::number);
}
float sheet_that_covers(float share) noexcept {
    return between(kSheetCover, share, &Cover::share, &Cover::number);
}

AirOver air_over(const Weather& weather, const Place& place, float sun_height, float eye) noexcept {
    // As it is under cumulus, and under a closed deck; between the two as the deck opens
    // (clouds_low_shapes.glsl, opened()).
    Weather open = weather;
    open.base += place.base;
    open.cover = covered_by_heaps(place.heaps);
    open.depth = 900.0F;
    open.rolls = 0.0F;
    open.cells = 0.0F;
    Weather closed = kOvercast;
    closed.base = open.base;
    if (place.sight > 0.0F) {
        open.sight = place.sight;
        closed.sight = place.sight;
    }
    // With a tenth of the sky left open all under it is in the shade.
    const float share =
        std::min(std::max(covered_by_sheet(place.closed), place.banks) / 0.9F, 1.0F);
    const LightLeft a = light_left(open, sun_height);
    // One that rains is full of water all through.
    const float rains = smoothstep(700.0F, 1600.0F, place.deep);
    closed.depth = std::min(place.deep, 1500.0F);
    LightLeft b = light_left(closed, sun_height);
    if (rains > 0.0F) {
        closed.depth = std::max(place.deep, 1501.0F);
        b.under_low = std::lerp(b.under_low, light_left(closed, sun_height).under_low, rains);
    }
    closed.depth = place.deep;
    const Air in_open = air_around(open, a, eye);
    const Air in_closed = air_around(closed, b, eye);
    // The grey sheet high above lets so much through (veils_let_through in clouds_veils.glsl).
    constexpr float kLid = 8200.0F;  // the height of cirrostratus
    const float lid = place.lid * (1.0F - smoothstep(kLid - 500.0F, kLid + 500.0F, eye));
    const float alone = 1.0F / (1.0F + 0.222F * 0.45F * lid / std::max(sun_height, 0.12F));

    // And middle cloud, if the eye is under it. There is some 0.45 g/kg of water in it.
    const float tau = 0.475F * 0.045F * place.mid_deep / std::max(sun_height, 0.25F);
    const float mid_takes =
        smoothstep(0.42F, 0.70F, place.mid_closed) * (1.0F - 1.0F / (1.0F + 0.24F * tau));
    const float mid_top = weather.base + place.mid_base + place.mid_deep;
    const float under_mid = 1.0F - mid_takes * (1.0F - smoothstep(mid_top - 0.6F * place.mid_deep,
                                                                  mid_top + 50.0F, eye));
    // Light goes to and fro between sheets: what they hold back adds up as resistances do, instead
    // of each taking its share of what the last one has left.
    const auto both = [](float u, float v) { return 1.0F / (1.0F / u + 1.0F / v - 1.0F); };
    const float under_low = std::lerp(a.under_low, b.under_low, share);
    const float under_high = both(alone, under_mid);
    const auto mix = [share](const float4& u, const float4& v) {
        return float4{std::lerp(u.x, v.x, share), std::lerp(u.y, v.y, share),
                      std::lerp(u.z, v.z, share), std::lerp(u.w, v.w, share)};
    };
    AirOver over{{under_low, under_high, both(under_low, under_high) / (under_low * under_high)},
                 {mix(in_open.mist, in_closed.mist), mix(in_open.shade, in_closed.shade)}};
    over.air.shade.w = 1.0F - under_high;

    over.mid_takes = mid_takes;
    return over;
}

}  // namespace viper::render::clouds
