#include <viper/render/clouds_weather.hpp>
#include <viper/sim/console.hpp>

#include <algorithm>
#include <array>
#include <clouds_boxes.h>
#include <cmath>
#include <format>
#include <limits>
#include <numbers>
#include <shared.h>
#include <type_traits>
#include <variant>

namespace viper::render::clouds {

namespace {

float smoothstep(float from, float to, float x) {
    const float t = std::clamp((x - from) / (to - from), 0.0F, 1.0F);
    return t * t * (3.0F - 2.0F * t);
}

// What can be changed by name, and from where to where.
struct Key {
    std::string_view name;
    double least;
    double most;
    std::variant<float Weather::*, std::uint32_t Weather::*> member;
    bool or_none = false;  // 0 as well
};
constexpr std::array kKeys{Key{"base", 600.0, 6000.0, &Weather::base},
                           Key{"depth", 200.0, 2800.0, &Weather::depth},
                           Key{"heap", 0.0, 8000.0, &Weather::heap},
                           Key{"heap-tall", 0.3, 4.0, &Weather::heap_tall},
                           Key{"cells", 0.0, 1.0, &Weather::cells},
                           Key{"cell", 300.0, 5000.0, &Weather::cell},
                           Key{"rolls", 0.0, 600.0, &Weather::rolls},
                           Key{"roll-long", 1.0, 8.0, &Weather::roll_long},
                           Key{"cirrus", 0.0, 1.0, &Weather::cirrus},
                           Key{"cirrostratus", 0.0, 1.0, &Weather::cirrostratus},
                           Key{"cirrocumulus", 0.0, 1.0, &Weather::cirrocumulus},
                           Key{"sight", 1.0, 300.0, &Weather::sight, true},
                           Key{"reach", 20.0, static_cast<double>(kFarthestReach), &Weather::reach},
                           Key{"seed", 0.0, 1.0e6, &Weather::seed},
                           Key{"closing", 0.0, 1.0, &Weather::closing}};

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
    Weather w = kOfTheTheatre;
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
    const Weather& like = named != nullptr ? *named : kOfTheTheatre;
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

static_assert(kPlacesWide == VIPER_AROUND_M);

std::vector<Place> places(const Weather& weather) {
    return before_a_front(weather);
}

Place between(const Place& a, const Place& b, float part) noexcept {
    const auto mix = [part](float u, float v) { return u + (v - u) * part; };
    return {
        mix(a.heaps, b.heaps),       mix(a.tall, b.tall),         mix(a.closed, b.closed),
        mix(a.base, b.base),         mix(a.deep, b.deep),         mix(a.sight, b.sight),
        mix(a.veil, b.veil),         mix(a.lid, b.lid),           mix(a.mid_closed, b.mid_closed),
        mix(a.mid_base, b.mid_base), mix(a.mid_deep, b.mid_deep), mix(a.mid_towers, b.mid_towers),
        mix(a.banks, b.banks)};
}

Place place_at(std::span<const Place> places, float x, float y) noexcept {
    const auto cell = [](float metres, float& part) {
        const float at = metres * (static_cast<float>(kPlaces) / VIPER_AROUND_M) - 0.5F;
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

std::optional<std::array<float, 2>> cloudy(const Weather& weather,
                                           std::span<const Place> places) noexcept {
    const auto sheet = [](const Place& p) {
        return p.closed > VIPER_BOX_CLOSED_LEAST || p.banks > VIPER_BOX_SHARE_LEAST;
    };
    const bool low = std::ranges::any_of(
        places, [&](const Place& p) { return p.heaps > VIPER_BOX_SHARE_LEAST || sheet(p); });
    const bool any_sheet = std::ranges::any_of(places, sheet);
    const bool middle = std::ranges::any_of(
        places, [](const Place& p) { return p.mid_closed > VIPER_BOX_CLOSED_LEAST; });
    if (!low && !middle) {
        return std::nullopt;
    }
    // Between a place with cloud and one without its base is somewhere between theirs: so both
    // count.
    std::array<float, 2> range{std::numeric_limits<float>::max(),
                               std::numeric_limits<float>::lowest()};
    const auto add = [&range](const gpu::BoxRange& more) {
        range = {std::min(range[0], more.low), std::max(range[1], more.high)};
    };
    // How far cumulus reach has a limit. So the highest may stand between a high base and a place
    // where they are tall, unless each base is taken with the tallest of all.
    float tall = 0.0F;
    float deep = 0.0F;
    for (const Place& p : places) {
        tall = std::max(tall, p.tall);
        deep = std::max(deep, p.deep);
    }
    for (const Place& p : places) {
        if (low) {
            add(gpu::box_low_clouds(p.base, tall, deep, any_sheet, weather.heap, weather.depth));
        }
        if (middle) {
            add(gpu::box_middle_clouds(p.mid_base, p.mid_deep));
        }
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
float sheet_that_fits(float base, float deep) noexcept {
    // Its rolls and swells stand out over that, and no base is quite level.
    constexpr float kOver = 200.0F + VIPER_BOX_UNEVEN_UP;
    return gpu::box_fitted(deep, VIPER_BOX_CLOUDS_TOP_M - kOver - base);
}

namespace {

// Low cloud that is alike all over the sky.
struct Layer {
    float base;   // above the ellipsoid (m)
    float depth;  // m
    float cover;  // share of the sky
    bool deck;    // closed, without a hole
    float sight;  // Weather::sight
};

// What it leaves of the light, on average.
float light_under(const Layer& low, float sun_height) noexcept {
    // Water: 0.15 g/kg and 1.8 more for each km up, in a deck only in its last 420 m, and in one
    // that rains 1.4 all through. 0.2 of extinction for a g/kg, and clouds are not that deep
    // everywhere.
    const float wet = low.deck ? std::min(low.depth, 420.0F) : low.depth;
    const float least = low.deck && low.depth > 1500.0F ? 1.4F : 0.15F;
    const float deep = 0.5F * 0.20F * (least * low.depth + 0.9e-3F * wet * wet);
    // What droplets have scattered many times gets through as 1 / (1 + 0.24 tau) of light that
    // comes aslant, for which cloud is about half as deep as for a view.
    const float tau = 0.475F * deep / std::max(sun_height, 0.25F);
    return 1.0F - low.cover * (1.0F - 1.0F / (1.0F + 0.24F * tau));
}

// `left`: light_under().
Air air_under(const Layer& layer, float left, float eye) noexcept {
    // Something dark is lost against the horizon where 2 % of the contrast is left.
    constexpr float kLost = 3.912F;
    const float top = layer.base + layer.depth;
    // Mist fills the air that is stirred from the ground: up to the clouds, thinner and thinner up
    // to their tops, or a little way into a closed deck.
    const float ends = layer.base + std::min(layer.depth, layer.deck ? 500.0F : 2000.0F);
    // Clear air takes light from what is far away, too, on average so much of it over a km.
    constexpr float kClearAir = 0.018F;
    float mist = layer.sight > 0.0F ? std::max(kLost / layer.sight - kClearAir, 0.0F) : 0.0F;
    float low = 1.0F - left;
    // From above closed cloud nothing is seen of what lies under it. The haze volume is too coarse
    // to know that, and would lay some of it before the cloud's top.
    if (layer.deck) {
        const float under = 1.0F - smoothstep(layer.base + 0.4F * layer.depth, top + 50.0F, eye);
        low *= under;
        mist *= under;
    }
    const float below = layer.deck && eye < layer.base ? 2.0F : 1.0F;
    return {{mist, 1.0e-3F * 0.8F * layer.base, 1.0e-3F * ends, below},
            {low, layer.base, top, 0.0F}};
}

}  // namespace

float smoke_ends(const Weather& weather, const Place& place) noexcept {
    // Nobody sees between a few clouds that smoke is not hidden by the one or other.
    constexpr float kFar = 20000.0F;
    const auto over = [](float begins, float share) {
        return begins + kFar * (1.0F - smoothstep(0.0F, 0.1F, share));
    };
    const float low =
        std::max({covered_by_heaps(place.heaps), covered_by_sheet(place.closed), place.banks});
    const gpu::BoxRange clouds =
        gpu::box_low_clouds(place.base, place.tall, place.deep, true, weather.heap, weather.depth);
    const gpu::BoxRange middle = gpu::box_middle_clouds(place.mid_base, place.mid_deep);
    return std::min(over(clouds.low, low), over(middle.low, covered_by_sheet(place.mid_closed)));
}

AirOver air_over(const Weather& weather, const Place& place, float sun_height, float eye) noexcept {
    // As it is under cumulus, and under a closed deck; between the two as the deck opens
    // (clouds_low_shapes.glsl, opened()).
    const float base = weather.base + place.base;
    const float sight = place.sight > 0.0F ? place.sight : weather.sight;
    const Layer open{base, 900.0F, covered_by_heaps(place.heaps), false, sight};
    Layer closed{base, std::min(place.deep, 1500.0F), 1.0F, true, sight};
    // With a tenth of the sky left open all under it is in the shade.
    const float share =
        std::min(std::max(covered_by_sheet(place.closed), place.banks) / 0.9F, 1.0F);
    const float under_open = light_under(open, sun_height);
    // One that rains is full of water all through.
    const float rains = smoothstep(700.0F, 1600.0F, place.deep);
    float under_closed = light_under(closed, sun_height);
    if (rains > 0.0F) {
        closed.depth = std::max(place.deep, 1501.0F);
        under_closed = std::lerp(under_closed, light_under(closed, sun_height), rains);
    }
    closed.depth = place.deep;
    const Air in_open = air_under(open, under_open, eye);
    const Air in_closed = air_under(closed, under_closed, eye);
    // The grey sheet high above lets so much through (veils_let_through in clouds_veils.glsl).
    constexpr float kLid = 8200.0F;  // the height of cirrostratus
    const float lid = place.lid * (1.0F - smoothstep(kLid - 500.0F, kLid + 500.0F, eye));
    const float alone = 1.0F / (1.0F + 0.222F * 0.45F * lid / std::max(sun_height, 0.12F));

    // And middle cloud, if the eye is under it. There is some 0.45 g/kg of water in it.
    // Between small towers it is as thin as their base.
    const float mid_deep = place.mid_deep * (1.0F - 0.75F * place.mid_towers);
    const float tau = 0.475F * 0.045F * mid_deep / std::max(sun_height, 0.25F);
    const float mid_takes =
        smoothstep(0.42F, 0.70F, place.mid_closed) * (1.0F - 1.0F / (1.0F + 0.24F * tau));
    const float mid_top = weather.base + place.mid_base + place.mid_deep;
    const float under_mid = 1.0F - mid_takes * (1.0F - smoothstep(mid_top - 0.6F * place.mid_deep,
                                                                  mid_top + 50.0F, eye));
    // Light goes to and fro between sheets: what they hold back adds up as resistances do, instead
    // of each taking its share of what the last one has left.
    const auto both = [](float u, float v) { return 1.0F / (1.0F / u + 1.0F / v - 1.0F); };
    const float under_low = std::lerp(under_open, under_closed, share);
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

namespace {

// The air for flat banks. The strongest eddies are as wide as the largest masses (m); how torn
// those are, 0..1; and how much longer than wide along the wind.
constexpr float kMasses = 10000.0F;
constexpr float kTorn = 0.15F;
constexpr float kStretch = 4.0F;
constexpr float kLargest = VIPER_WEATHER_TILE_M / 2.0F;
// Eddies are as high as wide up to this width (m): where the air lies still, and where clouds grow.
constexpr float kRoundStill = 30.0F;
constexpr float kRoundGrowing = 350.0F;
// Half the depth of the lid over the clouds, where warm dry air begins (m).
constexpr float kLidM = 125.0F;
// How high the grids are, but for some margin (m).
constexpr float kStirredHigh = 3200.0F;

// Larger ones spread sideways, for the air resists being lifted: high as (wide)^(5/9).
float eddy_height(float wide, float round) {
    return wide > round ? round * std::pow(wide / round, 5.0F / 9.0F) : wide;
}

}  // namespace

StillAir still_air(float up) noexcept {
    // Under the clouds the air is well mixed; it cools as it rises, until at their base it can hold
    // no more than it has. Above it gets drier, and much drier over the lid.
    constexpr float kDepth = VIPER_STIRRED_DEEP_M;
    const float over_lid = smoothstep(kDepth - kLidM, kDepth + kLidM, up);
    StillAir air{};
    air.water = 8.0F - 3.3e-3F * std::clamp(up, 0.0F, kDepth) - 3.0F * over_lid -
                0.8e-3F * std::max(up - kDepth, 0.0F);
    air.holds =
        8.0F - 5.3e-3F * std::min(up, 0.0F) - 2.8e-3F * std::max(up, 0.0F) + 3.0F * over_lid;
    air.water = std::max(air.water, 0.3F);
    return air;
}

std::vector<Eddies> eddy_sizes() {
    std::vector<Eddies> sizes;
    const float power = std::lerp(0.65F, 0.42F, kTorn);
    for (float wide = kLargest;; wide *= 0.5F) {
        Eddies e{};
        e.wide = wide;
        e.across = static_cast<int>(std::lround(VIPER_WEATHER_TILE_M / (0.5F * wide)));
        if (e.across > VIPER_STIRRED_SIZE) {
            break;
        }
        // The larger, the longer along the wind; small ones not at all.
        const float drawn =
            std::pow(kStretch, std::clamp(std::log2(wide / 400.0F) / 4.0F, 0.0F, 1.0F));
        e.along = std::max(static_cast<int>(std::lround(static_cast<float>(e.across) / drawn)), 2);
        e.drawn = static_cast<float>(e.across) / static_cast<float>(e.along);
        e.flat = eddy_height(wide, kRoundStill);
        e.tall = eddy_height(wide, kRoundGrowing);
        e.low = -VIPER_WEATHER_AIR_LOW_M;
        e.high = kStirredHigh - VIPER_WEATHER_FIELD_FLOOR_M + VIPER_WEATHER_AIR_OVER_M;
        e.layers = static_cast<int>(std::lround((e.high - e.low) / (0.5F * e.flat)));
        // The strongest make the largest masses; still larger ones get weaker again.
        const float over = wide / kMasses;
        e.strength = over < 1.0F ? std::pow(over, power) : 1.0F / over;
        // Still air lies in layers, which hold small eddies down: flat cloud stays smooth, and only
        // where clouds grow are their rims torn.
        e.still = std::lerp(std::lerp(0.3F, 0.9F, kTorn), 1.0F, smoothstep(300.0F, 2500.0F, wide));
        sizes.push_back(e);
    }
    return sizes;
}

std::vector<float4> eddy_air(const Eddies& eddies) {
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
            differs += (still_air(up + way).water - still_air(up - way).water) / kLooks;
        }
        const StillAir here = still_air(up);
        air[i] = {kStirred * std::abs(differs) * eddies.strength, here.water, here.holds,
                  eddies.still};
    }
    return air;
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
