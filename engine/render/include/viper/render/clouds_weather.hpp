// The weather that the clouds of --clouds-field weather come from: what kind of sky is wanted, and
// from that how water is spread in the air. After STEAM (https://github.com/thomasdewitt/STEAM):
// eddies of every size, each half as wide as the last, stir air that at rest holds a little less
// water than it could. Wherever there is more than it can hold is cloud
// (src/clouds_weather_pass.hpp).
//
// What makes that look like a sky:
//   - the largest eddies are 20 km wide, and smaller ones are weaker;
//   - large ones are flat and small ones round, for the air lies in layers and resists being
//   lifted.
//
// Everything follows from the weather's numbers and its seed. It repeats every VIPER_WEATHER_TILE_M
// without a seam.
#pragma once

#include <viper/render/math.hpp>

#include <array>
#include <cstdint>
#include <optional>
#include <string_view>
#include <vector>

namespace viper::render::clouds {

struct Weather {
    std::string_view name;
    float base = 2000.0F;   // height of the low clouds' base above the ellipsoid (m)
    float cover = 0.35F;    // share of the sky with low cloud, 0..1
    float size = 10000.0F;  // how wide the largest masses are, about (m)
    float depth = 1400.0F;  // how far low clouds reach up at most (m)
    float broken = 0.5F;    // 0: calm masses with even rims .. 1: torn into many pieces
    float growth = 0.4F;    // share of the sky where clouds heap up; elsewhere they lie flat
    float stretch = 1.5F;   // how much longer than wide the masses are, along the wind
    float deep = 0.0F;      // their optical depth, 0: as much water as their height gives
    float cells = 0.0F;     // how much a deck is turned over into rolls and heads, 0..1,
    float cell = 750.0F;    // and how far apart these are (m)
    float banks = 0.0F;     // share of the sky with flat banks of cloud above the low ones, 0..1
    float high = 0.0F;      // height of the banks' base above the ellipsoid (m); 0: right above
    float bank_depth = 460.0F;  // how thick they are (m),
    float bank_deep = 0.0F;     // their optical depth, 0: thick cloud
    float bank_cells = 0.0F;    // as cells and cell, for the banks
    float bank_cell = 350.0F;
    bool lenses = false;  // the banks are smooth lenses that stand in the waves behind mountains
    int storms = 0;  // in the square that repeats: one is alone, more than three stand in a line
    float storm_top = 10000.0F;  // how far over the base they reach (m)
    int levels = 1;              // at how many heights they lie, 1..4
    // Share of the sky with each kind of veil high above all that (clouds_veils.glsl), 0..1.
    float cirrus = 0.0F;
    float cirrostratus = 0.0F;
    float cirrocumulus = 0.0F;
    std::uint32_t seed = 1;
};

// Cumulus of many sizes with level bases, and wide gaps.
inline constexpr Weather kScattered{.name = "scattered"};
// A deck of wide masses of every size with deep gaps between them.
inline constexpr Weather kBroken{.name = "broken",
                                 .cover = 0.8F,
                                 .depth = 1800.0F,
                                 .broken = 0.1F,
                                 .growth = 0.8F,
                                 .stretch = 2.0F,
                                 .banks = 0.15F};
// Closed fields of low heads that end at open sky, and long flat banks above them.
inline constexpr Weather kBanks{.name = "banks",
                                .cover = 0.5F,
                                .depth = 500.0F,
                                .broken = 0.15F,
                                .growth = 0.35F,
                                .stretch = 4.0F,
                                .banks = 0.45F,
                                .levels = 2};
// Flat ragged sheets at several heights, one above the other.
inline constexpr Weather kLayers{.name = "layers",
                                 .cover = 0.4F,
                                 .depth = 900.0F,
                                 .growth = 0.3F,
                                 .stretch = 2.0F,
                                 .banks = 0.35F,
                                 .levels = 3};

// Winter high pressure: a closed deck of rolls, cirrus far above it.
inline constexpr Weather kOvercast{.name = "overcast",
                                   .base = 1150.0F,
                                   .cover = 1.0F,
                                   .depth = 380.0F,
                                   .broken = 0.35F,
                                   .growth = 0.15F,
                                   .stretch = 2.0F,
                                   .cells = 1.0F,
                                   .cirrus = 0.4F};

// "broken", "broken,cover=0.5,seed=3" or "cover=0.2": a weather by its name, or the first one, with
// some of its numbers changed. Nothing if it is not of that form.
[[nodiscard]] std::optional<Weather> parse_weather(std::string_view text) noexcept;

// Air at rest, `up` metres above the clouds' base, in g of water for each kg.
struct StillAir {
    float water;  // in it
    float holds;  // what it can hold, without cloud
};
[[nodiscard]] StillAir still_air(const Weather& weather, float up) noexcept;

// The space the clouds are stored in, over the square that repeats.
struct AirBox {
    int across;  // voxels
    int layers;
    float high;   // from VIPER_WEATHER_FIELD_FLOOR_M below the clouds' base up (m)
    float split;  // above this height over the base lies the upper storey (m),
    float gap;    // and this much clear air under it is left out
    [[nodiscard]] float voxel_m() const noexcept;
    [[nodiscard]] float layer_m() const noexcept { return high / static_cast<float>(layers); }
};
[[nodiscard]] AirBox air_box(const Weather& weather) noexcept;

// Eddies of one size, and the grid they are laid on: two cells to an eddy.
struct Eddies {
    float wide;   // m
    float drawn;  // how many times as long along the wind
    float flat;   // how high they are where the air lies still (m),
    float tall;   // and where clouds grow
    // Over that of eddies as wide as the largest masses, and how much of it is left where the air
    // lies still: in the lower storey, in the upper.
    std::array<float, 2> strength;
    std::array<float, 2> still;
    int along;   // cells of the grid along the wind,
    int across;  // across it,
    int layers;  // and in height
    float low;   // where it begins above the clouds' base (m),
    float high;  // and ends
    [[nodiscard]] float layer_m() const noexcept {
        return (high - low) / static_cast<float>(layers);
    }
};
// All sizes, the largest first. The grid of the last one is the field's, with a margin.
[[nodiscard]] std::vector<Eddies> eddy_sizes(const Weather& weather);
// How much weaker each size is than the one before.
[[nodiscard]] float eddy_falloff(const Weather& weather) noexcept;

// For each layer of their grid: x how strong the eddies are there on average (g/kg), y water in the
// air at rest, z what it can hold, w how much of x is left where the air lies still.
[[nodiscard]] std::vector<float4> eddy_air(const Weather& weather, const Eddies& eddies);

// An eddy `high` metres high changes the water by (middle - s) exp(-s / 2), s the square of the way
// from its middle over its size. The `middle` with which that adds up to nothing on its grid.
[[nodiscard]] float eddy_middle(float layer_m, float high) noexcept;

// A veil of ice and the numbers its map is made from (shaders/clouds_veil.comp).
struct Veil {
    float cover;   // share of the sky, 0: there is none
    float height;  // of its middle, above the ellipsoid (m)
    float thick;   // m
    float deep;    // optical depth where the map is 1
    float halo;    // how bright its ring around the sun is
    float bend;
    float trail_m;
    float hook;
    float head;
    float gain;
};
// The weather's, by VIPER_VEIL_*.
[[nodiscard]] std::array<Veil, 3> veils(const Weather& weather) noexcept;

// How wet the wettest place in each of many columns is, over what the air holds: how much drier it
// has to be for only this share of them to hold cloud (g/kg).
[[nodiscard]] float dryness(std::vector<float> wettest, float share);

}  // namespace viper::render::clouds
