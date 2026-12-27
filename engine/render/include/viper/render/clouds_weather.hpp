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
    float base = 2000.0F;    // height of the low clouds' base above the ellipsoid (m)
    float cover = 0.35F;     // share of the sky with low cloud, 0..1
    float size = 10000.0F;   // how wide the largest masses are, about (m)
    float depth = 1400.0F;   // how far low clouds reach up at most (m)
    float broken = 0.5F;     // 0: calm masses with even rims .. 1: torn into many pieces
    float growth = 0.4F;     // share of the sky where clouds heap up; elsewhere they lie flat
    float stretch = 1.5F;    // how much longer than wide the masses are, along the wind
    float heap = 0.0F;       // how wide the widest cumulus are where clouds grow (m), 0: none,
    float heap_tall = 1.5F;  // how high over half of that,
    float rows = 0.0F;       // and how far apart rows of them are along the wind (m), 0: in groups
    bool crowded = false;    // they stand so close that they make one field without ground
    float deep = 0.0F;       // their optical depth, 0: as much water as their height gives
    float cells = 0.0F;      // how much a deck is turned over into rolls and heads, 0..1,
    float cell = 750.0F;     // and how far apart these are (m)
    float rolls = 0.0F;      // how far the rolls of a deck stand out (m), that far apart, too,
    float roll_long = 3.2F;  // and how much longer than wide they are
    float banks = 0.0F;      // share of the sky with flat banks of cloud above the low ones, 0..1
    float high = 0.0F;       // height of the banks' base above the ellipsoid (m); 0: right above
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
    float fumes =
        0.0F;  // thin soft cloud in moist air: the share of light it takes over a km, at most
    float sight = 0.0F;  // how far one sees in the mist under the clouds (km), 0: there is none
    std::uint32_t seed = 1;
};

// Cumulus of many sizes with level bases, and wide gaps.
inline constexpr Weather kScattered{.name = "scattered",
                                    .cover = 0.3F,
                                    .depth = 1400.0F,
                                    .growth = 0.75F,
                                    .heap = 3200.0F,
                                    .heap_tall = 1.3F,
                                    .fumes = 0.5F,
                                    .sight = 70.0F};
// A deck of wide masses of every size with deep gaps between them.
inline constexpr Weather kBroken{.name = "broken",
                                 .cover = 0.8F,
                                 .depth = 1800.0F,
                                 .broken = 0.1F,
                                 .growth = 0.8F,
                                 .stretch = 2.0F,
                                 .banks = 0.15F,
                                 .fumes = 2.0F,
                                 .sight = 60.0F};
// Closed fields of low heads that end at open sky, and long flat banks above them.
inline constexpr Weather kBanks{.name = "banks",
                                .cover = 0.5F,
                                .depth = 500.0F,
                                .broken = 0.15F,
                                .growth = 0.35F,
                                .stretch = 4.0F,
                                .banks = 0.45F,
                                .levels = 2,
                                .fumes = 2.5F,
                                .sight = 60.0F};
// Flat ragged sheets at several heights, one above the other.
inline constexpr Weather kLayers{.name = "layers",
                                 .cover = 0.4F,
                                 .depth = 900.0F,
                                 .growth = 0.3F,
                                 .stretch = 2.0F,
                                 .banks = 0.35F,
                                 .levels = 3,
                                 .fumes = 2.5F,
                                 .sight = 60.0F};

// Whole skies, each a weather that comes with these layers one above the other.
// Winter high pressure: a closed deck of rolls, cirrus far above it.
inline constexpr Weather kOvercast{.name = "overcast",
                                   .base = 1150.0F,
                                   .cover = 1.0F,
                                   .depth = 420.0F,
                                   .broken = 0.05F,
                                   .growth = 0.0F,
                                   .stretch = 3.0F,
                                   .cells = 0.25F,
                                   .rolls = 130.0F,
                                   .cirrus = 0.4F,
                                   .fumes = 0.6F,
                                   .sight = 18.0F};
// Between two closed decks, in the warm air behind a front.
inline constexpr Weather kDecks{.name = "decks",
                                .base = 1250.0F,
                                .cover = 1.0F,
                                .depth = 620.0F,
                                .broken = 0.3F,
                                .growth = 1.0F,
                                .stretch = 1.5F,
                                .cells = 0.15F,
                                .cell = 950.0F,
                                .rolls = 240.0F,
                                .roll_long = 1.5F,
                                .banks = 1.0F,
                                .high = 4100.0F,
                                .bank_depth = 1000.0F,
                                .bank_deep = 12.0F,
                                .fumes = 0.8F,
                                .sight = 14.0F};
// A warm front comes: hooks of cirrus, then a veil that closes from one side, flat cumulus under
// it.
inline constexpr Weather kFrontFar{.name = "front-far",
                                   .base = 1550.0F,
                                   .cover = 0.14F,
                                   .size = 5000.0F,
                                   .depth = 260.0F,
                                   .growth = 1.0F,
                                   .heap = 1500.0F,
                                   .heap_tall = 0.5F,
                                   .cirrus = 0.45F,
                                   .cirrostratus = 0.7F,
                                   .fumes = 0.5F,
                                   .sight = 60.0F};
// Its middle: the sun as through ground glass, dark flat patches low down.
inline constexpr Weather kFrontNear{.name = "front-near",
                                    .base = 1450.0F,
                                    .cover = 0.35F,
                                    .size = 9000.0F,
                                    .depth = 280.0F,
                                    .broken = 0.1F,
                                    .growth = 0.1F,
                                    .stretch = 3.0F,
                                    .cells = 0.5F,
                                    .cell = 1800.0F,
                                    .banks = 1.0F,
                                    .high = 4000.0F,
                                    .bank_depth = 1500.0F,
                                    .bank_deep = 9.0F,
                                    .cirrostratus = 1.0F,
                                    .fumes = 1.2F,
                                    .sight = 25.0F};
// And the rain: one deep grey mass, rags under it.
inline constexpr Weather kRain{.name = "rain",
                               .base = 950.0F,
                               .cover = 0.4F,
                               .size = 5000.0F,
                               .depth = 260.0F,
                               .broken = 0.8F,
                               .growth = 0.6F,
                               .stretch = 2.0F,
                               .deep = 5.0F,
                               .banks = 1.0F,
                               .high = 1750.0F,
                               .bank_depth = 4200.0F,
                               .bank_deep = 45.0F,
                               .fumes = 2.0F,
                               .sight = 6.0F};
// A cold front: storms side by side, congestus before them.
inline constexpr Weather kStormLine{.name = "storm-line",
                                    .base = 1500.0F,
                                    .cover = 0.35F,
                                    .depth = 2400.0F,
                                    .growth = 1.0F,
                                    .heap = 4200.0F,
                                    .heap_tall = 1.9F,
                                    .storms = 4,
                                    .cirrus = 0.3F,
                                    .fumes = 1.8F,
                                    .sight = 40.0F};
// A summer afternoon with one storm.
inline constexpr Weather kStorm{.name = "storm",
                                .base = 2000.0F,
                                .cover = 0.28F,
                                .depth = 2000.0F,
                                .growth = 0.9F,
                                .heap = 3800.0F,
                                .heap_tall = 1.6F,
                                .storms = 1,
                                .cirrus = 0.15F,
                                .fumes = 1.8F,
                                .sight = 45.0F};
// Cold air behind a front: towers of every height with wide gaps.
inline constexpr Weather kCongestus{.name = "congestus",
                                    .base = 1500.0F,
                                    .cover = 0.45F,
                                    .depth = 2000.0F,
                                    .growth = 1.0F,
                                    .heap = 4000.0F,
                                    .heap_tall = 1.7F,
                                    .fumes = 0.6F,
                                    .sight = 70.0F};
// Moist air over warm sea or before thunder: congestus shoulder to shoulder, turrets on masses,
// here and there a tower far over all, and the ice of others high above.
inline constexpr Weather kCongestusOvercast{.name = "congestus-overcast",
                                            .base = 1000.0F,
                                            .cover = 1.0F,
                                            .depth = 2400.0F,
                                            .broken = 0.6F,
                                            .growth = 1.0F,
                                            .crowded = true,
                                            .cirrus = 0.3F,
                                            .cirrostratus = 0.45F,
                                            .fumes = 1.0F,
                                            .sight = 35.0F};
// Dry wind after a front: rows of small cumulus along it.
inline constexpr Weather kStreets{.name = "streets",
                                  .base = 1700.0F,
                                  .cover = 0.18F,
                                  .depth = 700.0F,
                                  .growth = 1.0F,
                                  .heap = 1500.0F,
                                  .heap_tall = 1.4F,
                                  .rows = 4500.0F,
                                  .cirrus = 0.1F,
                                  .fumes = 0.3F,
                                  .sight = 100.0F};
// The morning before thunder: turrets in rows on one level base.
inline constexpr Weather kTurrets{.name = "turrets",
                                  .base = 1400.0F,
                                  .cover = 0.0F,
                                  .depth = 300.0F,
                                  .growth = 0.9F,
                                  .stretch = 4.0F,
                                  .banks = 0.32F,
                                  .high = 4100.0F,
                                  .bank_depth = 850.0F,
                                  .bank_deep = 14.0F,
                                  .bank_cells = 0.6F,
                                  .bank_cell = 800.0F,
                                  .cirrus = 0.3F,
                                  .fumes = 0.7F,
                                  .sight = 30.0F};
// A mackerel sky: small heads in rows, ripples and threads far above.
inline constexpr Weather kMackerel{.name = "mackerel",
                                   .base = 1400.0F,
                                   .cover = 0.0F,
                                   .depth = 300.0F,
                                   .broken = 0.4F,
                                   .growth = 1.0F,
                                   .stretch = 2.5F,
                                   .banks = 0.88F,
                                   .high = 4400.0F,
                                   .bank_depth = 320.0F,
                                   .bank_deep = 6.0F,
                                   .bank_cells = 1.0F,
                                   .bank_cell = 420.0F,
                                   .cirrus = 0.2F,
                                   .cirrocumulus = 0.0F,
                                   .fumes = 0.7F,
                                   .sight = 50.0F};
// Wind over mountains: smooth lenses one above the other, in the same place all day.
inline constexpr Weather kWaves{.name = "waves",
                                .base = 2300.0F,
                                .cover = 0.05F,
                                .depth = 400.0F,
                                .growth = 0.8F,
                                .banks = 0.5F,
                                .high = 5200.0F,
                                .bank_depth = 1300.0F,
                                .bank_deep = 9.0F,
                                .lenses = true,
                                .cirrus = 0.3F,
                                .fumes = 0.4F};
// High fog under a winter high: a low flat lid, clear above.
inline constexpr Weather kHighFog{.name = "high-fog",
                                  .base = 780.0F,
                                  .cover = 1.0F,
                                  .depth = 260.0F,
                                  .broken = 0.2F,
                                  .growth = 0.0F,
                                  .stretch = 2.0F,
                                  .cells = 0.2F,
                                  .cell = 480.0F,
                                  .rolls = 70.0F,
                                  .roll_long = 1.4F,
                                  .fumes = 1.0F,
                                  .sight = 8.0F};
// All that have a name.
inline constexpr std::array<const Weather*, 18> kWeathers{
    &kScattered,         &kBroken,    &kBanks,   &kLayers,    &kOvercast, &kDecks,
    &kFrontFar,          &kFrontNear, &kRain,    &kStormLine, &kStorm,    &kCongestus,
    &kCongestusOvercast, &kStreets,   &kTurrets, &kMackerel,  &kWaves,    &kHighFog};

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
    float ends;   // no cloud of the upper storey over this height, without the gap (m)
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

// What is left on average of the light on the air under the low clouds, and under the banks if
// those are a storey of their own: 1 all of it.
struct LightLeft {
    float under_low;
    float under_high;
};
// `sun_height`: its sine.
[[nodiscard]] LightLeft light_left(const Weather& weather, float sun_height) noexcept;

// What the air is like for an eye at a height above the ellipsoid (m): for the frame uniforms of
// the same names (shaders/shared.h).
struct Air {
    float4 mist;
    float4 shade;
};
[[nodiscard]] Air air_around(const Weather& weather, const LightLeft& left, float eye) noexcept;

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
