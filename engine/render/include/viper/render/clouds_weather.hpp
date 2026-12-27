// The weather that the clouds of --clouds-field weather grow in: what kind of sky is wanted, and
// from that the two things their simulation starts with (src/clouds_weather_pass.hpp).
//
//   map   where there are masses of cloud, how far inside one a place is, and how tall they stand;
//   air   how warm and how moist the air between them is at each height.
//
// Everything follows from the weather's numbers and its seed, the same on every platform. The map
// repeats every VIPER_WEATHER_TILE_M without a seam.
#pragma once

#include <viper/render/math.hpp>

#include <cstdint>
#include <optional>
#include <string_view>
#include <vector>

namespace viper::render::clouds {

struct Weather {
    std::string_view name;
    float cover = 0.3F;     // share of the sky with low cloud, 0..1
    float size = 12000.0F;  // how wide the largest masses are, about (m)
    float depth = 1400.0F;  // how tall the tallest are (m)
    float broken = 0.5F;    // 0: closed masses with even rims .. 1: torn into many pieces
    float growth = 0.3F;    // share of the sky where heads grow; elsewhere lie long calm banks
    float stretch = 1.8F;   // how much longer than wide the masses are, along the wind
    float wind = 0.0F;      // how much faster it blows each km higher up (m/s): draws clouds out
    float banks = 0.0F;     // share of the sky with flat banks of cloud above the low ones, 0..1
    int levels = 1;         // at how many heights they lie, 1..4: each has a share of its own
    bool still = false;     // lies in layers (layer_maps) instead of being simulated
    std::uint32_t seed = 1;
};

// Large cumulus with level bases, crowds of small ones beside them, wide gaps.
inline constexpr Weather kScattered{.name = "scattered"};
// A deck of wide masses of every size with deep gaps between them.
inline constexpr Weather kBroken{.name = "broken",
                                 .cover = 0.66F,
                                 .size = 6500.0F,
                                 .depth = 620.0F,
                                 .broken = 0.6F,
                                 .growth = 0.35F,
                                 .stretch = 3.0F,
                                 .banks = 0.16F,
                                 .levels = 3,
                                 .still = true};
// Closed fields of low heads that end at open sky, and long flat banks above them.
inline constexpr Weather kBanks{.name = "banks",
                                .cover = 0.42F,
                                .size = 9000.0F,
                                .depth = 380.0F,
                                .broken = 0.5F,
                                .growth = 0.4F,
                                .stretch = 3.0F,
                                .banks = 0.3F,
                                .levels = 4,
                                .still = true};

// Flat ragged sheets at several heights, one above the other.
inline constexpr Weather kLayers{.name = "layers",
                                 .cover = 0.25F,
                                 .size = 5000.0F,
                                 .depth = 300.0F,
                                 .broken = 1.0F,
                                 .growth = 0.25F,
                                 .stretch = 3.0F,
                                 .banks = 0.15F,
                                 .levels = 4,
                                 .still = true};

// "broken", "broken,cover=0.5,seed=3" or "cover=0.2": a weather by its name, or the first one, with
// some of its numbers changed. Nothing if it is not of that form.
[[nodiscard]] std::optional<Weather> parse_weather(std::string_view text) noexcept;

// A square of VIPER_WEATHER_MAP_SIZE texels a side over one repeat, east fastest:
//   x  how far inside a mass of low cloud, 0 at its rim, about 1 in the middle of a large one,
//   below 0
//      outside
//   y  how tall it is there (m)
//   z  as x, for the banks above
//   w  how thick a bank is there (m)
[[nodiscard]] std::vector<float4> weather_map(const Weather& weather);

// Clouds that lie in layers: long continuous banks, thin towards their edges. For each layer, the
// low clouds first and then the high banks, a square of VIPER_WEATHER_LAYER_MAP_SIZE texels a side
// over one repeat, east fastest:
//   x  how thick it is (m), below 0 beside it, falling off slowly on both sides of its edge
//   y  how much cumulus grows out of it, 0..1
//   z  its underside above the clouds' base (m)
[[nodiscard]] std::vector<float4> layer_maps(const Weather& weather);
[[nodiscard]] int layer_count(const Weather& weather) noexcept;

// The air between the clouds, for each of `layers` cells of `cell_m` metres, the lowest
// VIPER_WEATHER_GROUND_M below the clouds' base:
//   x  potential temperature (K)
//   y  water in it (g/kg)
//   z  temperature over potential temperature
//   w  pressure (Pa)
[[nodiscard]] std::vector<float4> resting_air(const Weather& weather, float cell_m, int layers);

// The most water air of this potential temperature can hold without making cloud (g/kg).
[[nodiscard]] float most_vapour(float theta, float exner, float pressure) noexcept;

}  // namespace viper::render::clouds
