// The weather that the clouds come from: what kind of sky is wanted, and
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
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace viper::render::clouds {

// What the storey of cloud above the low ones is made of.
enum class Upper : std::uint8_t {
    Sheets,   // flat, torn or closed as eddies make them
    Heads,    // small heads in rows, thin at their rims (altocumulus)
    Turrets,  // on level bands along the wind (altocumulus castellanus)
    Lenses,   // smooth plates one above the other in the waves behind mountains
};

inline constexpr float kFarthestReach = 500.0F;  // km

struct Weather {
    std::string_view name;
    // Height of the low clouds' base above the ellipsoid (m). In the desert cumulus begin so high
    // that only the highest mountains reach them; wide sheets lie lower, and peaks stand out of
    // them.
    float base = 2000.0F;
    float cover = 0.35F;    // share of the sky with low cloud, 0..1
    float size = 10000.0F;  // how wide the largest masses, or groups of cumulus, are, about (m)
    float depth = 1400.0F;  // how far low clouds reach up at most (m)
    float broken = 0.5F;    // 0: calm masses with even rims .. 1: torn into many pieces
    float growth = 0.4F;    // share of the sky where clouds heap up; elsewhere they lie flat
    float stretch = 1.5F;   // how much longer than wide the masses are, along the wind
    // Cumulus, 0: none. Clusters of turrets on one level base, as shapes and not as water: about
    // twice as far apart as the widest turrets are (m),
    float heap = 0.0F;
    float heap_tall = 1.5F;  // how high the best of them grow over their radius,
    float rows = 0.0F;       // and how far apart rows of them are along the wind (m), 0: in groups
    // They stand so close that they make one field without ground; with `rolls` they are low heads,
    // side by side along these.
    bool crowded = false;
    float cells = 0.0F;      // how much a deck is turned over into rolls and heads, 0..1,
    float cell = 750.0F;     // and how far apart these are (m)
    float rolls = 0.0F;      // how far the rolls of a deck stand out (m), that far apart, too,
    float roll_long = 3.2F;  // and how much longer than wide they are
    float banks = 0.0F;      // share of the sky with flat banks of cloud above the low ones, 0..1
    float high = 0.0F;       // height of the banks' base above the ellipsoid (m); 0: right above
    float bank_depth = 460.0F;  // how thick they are (m),
    float bank_deep = 0.0F;     // their optical depth, 0: thick cloud
    float bank_folds = 0.0F;    // and by how much of that a closed sheet is thinner in places
    Upper upper = Upper::Sheets;
    float bank_cell = 350.0F;  // how far apart small heads are (m)
    int storms = 0;  // in the square that repeats: one is alone, more than three stand in a line
    float storm_top = 10000.0F;  // how far over the base they reach (m)
    int levels = 1;              // at how many heights they lie, 1..4
    // Share of the sky with each kind of veil high above all that (clouds_veils.glsl), 0..1.
    float cirrus = 0.0F;
    float cirrostratus = 0.0F;
    float cirrocumulus = 0.0F;
    float soft =
        0.0F;  // thin soft cloud in moist air: the share of light it takes over a km, at most
    float wisps = 0.0F;  // how much of the moist air round sheets is thin torn cloud, 0..1
    // Lit by light that is followed from droplet to droplet, as cumulus always are: brighter inside
    // than at their rims, and grey in the shade.
    bool glows = false;
    // How far one sees under the clouds, through air and mist (km), 0: there is no mist, some 220.
    // In the desert that is not much less in fair weather.
    float sight = 0.0F;
    // No cloud is drawn farther away than this (km), and they fade out up to there: very thin ones
    // that stand alone are only met by chance so far away, and would break up into pieces.
    float reach = kFarthestReach;
    std::uint32_t seed = 1;
    // Fair weather that closes from one side, as before a front (places()): 0 it begins .. 1 all is
    // closed. Below 0 the sky is the same everywhere.
    float closing = -1.0F;
    // They lie in boxes around the aircraft and go on for hundreds of km, each place with its own
    // numbers (src/clouds_around.hpp), instead of in one square that repeats.
    bool around = false;
    // Voxels so many times as wide and high: quick to make and small, for tests without a graphics
    // card.
    std::uint32_t coarse = 1;
    friend bool operator==(const Weather&, const Weather&) = default;
};

// Cumulus of many sizes with level bases, and wide gaps.
inline constexpr Weather kScattered{.name = "scattered",
                                    .base = 3100.0F,
                                    .cover = 0.32F,
                                    .size = 5000.0F,
                                    .depth = 1400.0F,
                                    .growth = 1.0F,
                                    .heap = 3600.0F,
                                    .heap_tall = 0.75F,
                                    .sight = 200.0F};
// A deck of wide masses of every size with deep gaps between them.
inline constexpr Weather kBroken{.name = "broken",
                                 .cover = 0.8F,
                                 .depth = 1800.0F,
                                 .broken = 0.1F,
                                 .growth = 0.8F,
                                 .stretch = 2.0F,
                                 .banks = 0.15F,
                                 .wisps = 1.0F,
                                 .glows = true,
                                 .sight = 120.0F};
// Closed fields of low heads that end at open sky, and long flat banks above them.
inline constexpr Weather kBanks{.name = "banks",
                                .cover = 0.5F,
                                .depth = 500.0F,
                                .broken = 0.15F,
                                .growth = 0.35F,
                                .stretch = 4.0F,
                                .banks = 0.45F,
                                .levels = 2,
                                .wisps = 1.0F,
                                .glows = true,
                                .sight = 130.0F};
// Flat ragged sheets at several heights, one above the other.
inline constexpr Weather kLayers{.name = "layers",
                                 .cover = 0.4F,
                                 .depth = 900.0F,
                                 .growth = 0.3F,
                                 .stretch = 2.0F,
                                 .banks = 0.35F,
                                 .levels = 3,
                                 .wisps = 1.0F,
                                 .glows = true,
                                 .sight = 140.0F};

// Whole skies, each a weather that comes with these layers one above the other.
// Winter high pressure: a closed deck of rolls, cirrus far above it.
inline constexpr Weather kOvercast{.name = "overcast",
                                   .base = 1500.0F,
                                   .cover = 1.0F,
                                   .depth = 420.0F,
                                   .broken = 0.05F,
                                   .growth = 0.0F,
                                   .stretch = 3.0F,
                                   .crowded = true,
                                   .cells = 0.25F,
                                   .rolls = 175.0F,
                                   .cirrus = 0.4F,
                                   .soft = 0.4F,
                                   .sight = 18.0F};
// Between two closed decks, in the warm air behind a front.
inline constexpr Weather kDecks{.name = "decks",
                                .base = 2000.0F,
                                .cover = 1.0F,
                                .depth = 480.0F,
                                .broken = 0.3F,
                                .growth = 1.0F,
                                .stretch = 1.5F,
                                .crowded = true,
                                .cells = 0.15F,
                                .cell = 850.0F,
                                .rolls = 185.0F,
                                .roll_long = 1.5F,
                                .banks = 1.0F,
                                .high = 4100.0F,
                                .bank_depth = 1000.0F,
                                .bank_deep = 60.0F,
                                .bank_folds = 0.6F,
                                .soft = 0.5F,
                                .sight = 22.0F};
// A warm front comes: hooks of cirrus, then a veil that closes from one side, flat cumulus under
// it.
inline constexpr Weather kFrontFar{.name = "front-far",
                                   .base = 2900.0F,
                                   .cover = 0.16F,
                                   .size = 3000.0F,
                                   .depth = 420.0F,
                                   .growth = 1.0F,
                                   .heap = 2600.0F,
                                   .heap_tall = 0.35F,
                                   .cirrus = 0.45F,
                                   .cirrostratus = 0.7F,
                                   .sight = 150.0F};
// Its middle: the sun as through ground glass, dark flat patches low down.
inline constexpr Weather kFrontNear{.name = "front-near",
                                    .base = 2000.0F,
                                    .cover = 0.4F,
                                    .size = 9000.0F,
                                    .depth = 280.0F,
                                    .broken = 0.1F,
                                    .growth = 0.1F,
                                    .stretch = 3.0F,
                                    .heap = 2200.0F,
                                    .heap_tall = 0.3F,
                                    .cells = 0.5F,
                                    .cell = 1800.0F,
                                    .banks = 1.0F,
                                    .high = 4000.0F,
                                    .bank_depth = 1500.0F,
                                    .bank_deep = 30.0F,
                                    .bank_folds = 0.55F,
                                    .cirrostratus = 1.0F,
                                    .soft = 0.6F,
                                    .sight = 25.0F};
// And the rain: an overcast far deeper and darker than the other, with fog under it.
inline constexpr Weather kRain{.name = "rain",
                               .base = 1700.0F,
                               .cover = 1.0F,
                               .depth = 2300.0F,
                               .broken = 0.05F,
                               .growth = 0.0F,
                               .stretch = 3.0F,
                               .crowded = true,
                               .cells = 0.25F,
                               .rolls = 110.0F,
                               .cirrus = 0.4F,
                               .soft = 0.4F,
                               .sight = 4.0F};
// A cold front: storms side by side, congestus before them.
inline constexpr Weather kStormLine{.name = "storm-line",
                                    .base = 2700.0F,
                                    .cover = 0.38F,
                                    .size = 3000.0F,
                                    .depth = 2400.0F,
                                    .growth = 1.0F,
                                    .heap = 3600.0F,
                                    .heap_tall = 1.3F,
                                    .storms = 4,
                                    .cirrus = 0.3F,
                                    .soft = 0.25F,
                                    .sight = 90.0F};
// A summer afternoon with one storm.
inline constexpr Weather kStorm{.name = "storm",
                                .base = 3000.0F,
                                .cover = 0.32F,
                                .size = 7000.0F,
                                .depth = 2000.0F,
                                .growth = 1.0F,
                                .heap = 3600.0F,
                                .heap_tall = 1.2F,
                                .storms = 1,
                                .cirrus = 0.15F,
                                .soft = 0.25F,
                                .sight = 130.0F};
// Cold air behind a front: towers of every height with wide gaps.
inline constexpr Weather kCongestus{.name = "congestus",
                                    .base = 3200.0F,
                                    .cover = 0.45F,
                                    .size = 8000.0F,
                                    .depth = 2000.0F,
                                    .growth = 1.0F,
                                    .heap = 3600.0F,
                                    .heap_tall = 2.5F,
                                    .sight = 200.0F};
// Moist air over warm sea or before thunder: congestus shoulder to shoulder, turrets on masses,
// here and there a tower far over all, and the ice of others high above.
inline constexpr Weather kCongestusOvercast{.name = "congestus-overcast",
                                            .base = 2000.0F,
                                            .cover = 1.0F,
                                            .depth = 2400.0F,
                                            .broken = 0.6F,
                                            .growth = 1.0F,
                                            .crowded = true,
                                            .cirrus = 0.12F,
                                            .cirrostratus = 0.0F,
                                            .soft = 0.0F,
                                            .sight = 22.0F};
// Dry wind after a front: rows of small cumulus along it.
inline constexpr Weather kStreets{.name = "streets",
                                  .base = 3000.0F,
                                  .cover = 0.26F,
                                  .size = 2500.0F,
                                  .depth = 700.0F,
                                  .growth = 1.0F,
                                  .heap = 2800.0F,
                                  .heap_tall = 0.7F,
                                  .rows = 6000.0F,
                                  .cirrus = 0.1F,
                                  .sight = 200.0F};
// The morning before thunder: turrets in rows on one level base.
inline constexpr Weather kTurrets{.name = "turrets",
                                  .base = 1400.0F,
                                  .cover = 0.0F,
                                  .depth = 300.0F,
                                  .banks = 0.36F,
                                  .high = 4100.0F,
                                  .bank_depth = 1100.0F,
                                  .bank_deep = 36.0F,
                                  .upper = Upper::Turrets,
                                  .cirrus = 0.3F,
                                  .soft = 0.2F,
                                  .sight = 140.0F};
// A mackerel sky: small heads in rows, ripples and threads far above.
inline constexpr Weather kMackerel{.name = "mackerel",
                                   .base = 1400.0F,
                                   .cover = 0.0F,
                                   .depth = 300.0F,
                                   .banks = 0.8F,
                                   .high = 4400.0F,
                                   .bank_depth = 300.0F,
                                   .bank_deep = 9.0F,
                                   .upper = Upper::Heads,
                                   .bank_cell = 430.0F,
                                   .cirrus = 0.2F,
                                   .soft = 0.35F,
                                   .sight = 150.0F};
// Wind over mountains: smooth lenses one above the other, in the same place all day.
inline constexpr Weather kWaves{.name = "waves",
                                .base = 2300.0F,
                                .cover = 0.0F,
                                .depth = 400.0F,
                                .banks = 0.6F,
                                .high = 5200.0F,
                                .bank_depth = 1300.0F,
                                .bank_deep = 40.0F,
                                .upper = Upper::Lenses,
                                .cirrus = 0.3F,
                                .reach = 170.0F};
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
                                  .rolls = 48.0F,
                                  .roll_long = 1.4F,
                                  .soft = 0.5F,
                                  .sight = 8.0F};
// Fair weather on one side, a closed deck on the other: heads stand closer and closer, and their
// bases come down.
inline constexpr Weather kChanging{.name = "changing",
                                   .base = 1600.0F,
                                   .cover = 0.45F,
                                   .size = 5000.0F,
                                   .depth = 1400.0F,
                                   .growth = 1.0F,
                                   .stretch = 2.0F,
                                   .heap = 3600.0F,
                                   .heap_tall = 0.9F,
                                   .cells = 0.25F,
                                   .rolls = 175.0F,
                                   .cirrus = 0.2F,
                                   .sight = 90.0F,
                                   .closing = 0.5F};
// The same over hundreds of km: `closing` says how far the deck has come. What the weather of a
// theatre looks like is made of this, too, with other places().
inline constexpr Weather kAround{.name = "around",
                                 .base = 700.0F,
                                 .cover = 0.45F,
                                 .depth = 1400.0F,
                                 .growth = 1.0F,
                                 .stretch = 2.0F,
                                 .heap = 3600.0F,
                                 .heap_tall = 0.9F,
                                 .cells = 0.25F,
                                 .rolls = 175.0F,
                                 .cirrus = 0.35F,
                                 .cirrostratus = 0.35F,
                                 .sight = 90.0F,
                                 .reach = 255.0F,
                                 .closing = 0.5F,
                                 .around = true};
// The weather of the theatre: places that are not from places() but from Renderer::set_places.
inline constexpr Weather kOfTheTheatre = [] {
    Weather w = kAround;
    w.name = "weather";
    w.closing = -1.0F;
    return w;
}();
// All that have a name.
inline constexpr std::array<const Weather*, 21> kWeathers{
    &kScattered,         &kBroken,    &kBanks,       &kLayers,    &kOvercast, &kDecks,
    &kFrontFar,          &kFrontNear, &kRain,        &kStormLine, &kStorm,    &kCongestus,
    &kCongestusOvercast, &kStreets,   &kTurrets,     &kMackerel,  &kWaves,    &kHighFog,
    &kChanging,          &kAround,    &kOfTheTheatre};

// "broken", "broken,cover=0.5,seed=3" or "cover=0.2": a weather by its name, or the first one, with
// some of its numbers changed. Nothing if it is not of that form.
[[nodiscard]] std::optional<Weather> parse_weather(std::string_view text);
// The text that parse_weather makes it from again.
[[nodiscard]] std::string weather_text(const Weather& weather);

// Air at rest, `up` metres above the clouds' base, in g of water for each kg.
struct StillAir {
    float water;  // in it
    float holds;  // what it can hold, without cloud
};
[[nodiscard]] StillAir still_air(const Weather& weather, float up) noexcept;

// What clouds are like at a place (clouds_low_shapes.glsl).
struct Place {
    float heaps = 0.0F;   // share of the sky with cumulus, 0..1
    float tall = 0.75F;   // how high they grow over their radius
    float closed = 0.0F;  // 0: there is no sheet of low heads, 1: one without a hole
    float base = 0.0F;    // over that of the sky (m)
    float deep = 420.0F;  // how deep the sheet is (m); more than a km brings rain
    float sight = 0.0F;   // Weather::sight, 0: the sky's own
    float veil = 1.0F;    // how much there is of the veils high above, over what the sky says
    float lid = 0.0F;     // optical depth of a grey sheet up there
    // Middle cloud, a sheet of its own: as `closed`, `base` and `deep`. Only around the aircraft.
    float mid_closed = 0.0F;
    float mid_base = 3500.0F;
    float mid_deep = 300.0F;
    // Share of the sky with flat low banks, calm in the middle and torn at their rims, `deep`
    // metres deep. Only around the aircraft.
    float banks = 0.0F;
};
// How much of the sky such clouds cover, seen from straight above, and the number for a share of
// it.
[[nodiscard]] float covered_by_heaps(float heaps) noexcept;
[[nodiscard]] float covered_by_sheet(float closed) noexcept;
[[nodiscard]] float heaps_that_cover(float share) noexcept;
[[nodiscard]] float sheet_that_covers(float share) noexcept;
// On a grid over places_wide() metres, kPlaces along each side, which repeats after that.
inline constexpr int kPlaces = 64;
[[nodiscard]] float places_wide(const Weather& weather) noexcept;
[[nodiscard]] std::vector<Place> places(const Weather& weather);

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
// Height of the upper storey's base over that of the low clouds, without what is left out (m).
[[nodiscard]] float upper_base(const Weather& weather) noexcept;
// Up to this height over the low clouds' base no sky is seen above, for a closed upper storey hides
// it (m); 0 if there is none.
[[nodiscard]] float lid_over(const Weather& weather) noexcept;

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
    float again;  // how many times as bright it is between two closed decks: light goes to and fro
};
// `sun_height`: its sine.
// Whether they are a closed field of cumulus, with valleys that end in cloud, and not a deck.
[[nodiscard]] constexpr bool field_with_valleys(const Weather& weather) noexcept {
    return weather.crowded && weather.rolls <= 0.0F;
}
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
[[nodiscard]] float dryness(std::vector<float> wettest,
                            float share);  // Part of the way from one to the other, 0..1.
[[nodiscard]] Place between(const Place& a, const Place& b, float part) noexcept;
// A place between those of places(), `x` and `y` in the field (m), `wide`: places_wide().
[[nodiscard]] Place place_at(std::span<const Place> places, float wide, float x, float y) noexcept;
// Between which heights over the sky's base there may be any cloud at a place (m), for
// Weather::around.
[[nodiscard]] std::array<float, 2> cloudy(const Weather& weather, const Place& place) noexcept;
// Both at once, for a place: what the clouds over it leave of the light, and the air there.
struct AirOver {
    LightLeft left;
    Air air;
    float mid_takes = 0.0F;  // of the light, what middle clouds take from what lies under them
};
[[nodiscard]] AirOver air_over(const Weather& weather, const Place& place, float sun_height,
                               float eye) noexcept;

}  // namespace viper::render::clouds
