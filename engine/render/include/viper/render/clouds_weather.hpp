// The weather's clouds as numbers. What the weather is like at each place, some 10 km apart, is a
// Place; what is the same everywhere is in Weather. The GPU makes the clouds from both, as shapes,
// in boxes around the aircraft (src/clouds_around.hpp); the light and the haze under them, which
// the CPU needs, are worked out here.
//
// Flat banks are cut out of air that eddies have stirred, after STEAM
// (https://github.com/thomasdewitt/STEAM): eddies of every size, each half as wide as the last,
// stir air that at rest holds a little less water than it could. Wherever there is more than it can
// hold is cloud.
//
// Up to e16eb37 (31 Dec 2026) there were also 18 skies by name, made from such air alone: see
// engine/render/README.md.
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

inline constexpr float kFarthestReach = 500.0F;  // km

struct Weather {
    std::string_view name;
    // Height above the ellipsoid that Place::base counts from (m).
    float base = 700.0F;
    float depth = 1400.0F;   // how far cumulus reach up, about: half as far again at most (m)
    float heap = 3600.0F;    // the widest cumulus are half as wide as this (m)
    float heap_tall = 0.9F;  // how high the best of them grow over their radius, in fair weather
    float cells = 0.25F;     // how much a deck is turned over into rolls and heads, 0..1,
    float cell = 750.0F;     // and how far apart these are (m)
    float rolls = 175.0F;    // how far the rolls of a deck stand out (m), that far apart, too,
    float roll_long = 3.2F;  // and how much longer than wide they are
    // Share of the sky with each kind of veil high above all that (clouds_veils.glsl), 0..1.
    float cirrus = 0.35F;
    float cirrostratus = 0.35F;
    float cirrocumulus = 0.0F;
    // How far one sees under the clouds in fair weather, through air and mist (km), 0: there is no
    // mist, some 220.
    float sight = 90.0F;
    // No cloud is drawn farther away than this (km), and they fade out up to there.
    float reach = 255.0F;
    std::uint32_t seed = 1;
    // Of kAround, how far the front has come: 0 it begins .. 1 all is closed.
    float closing = 0.5F;
    friend bool operator==(const Weather&, const Weather&) = default;
};

// The weather of the theatre: its places come from Renderer::set_places.
inline constexpr Weather kOfTheTheatre{.name = "weather"};
// Without a weather model, for tests: fair weather on one side, a closed deck on the other, as
// before a front (places()).
inline constexpr Weather kAround{.name = "around"};
inline constexpr std::array<const Weather*, 2> kWeathers{&kOfTheTheatre, &kAround};

// "around", "around,closing=0.8,seed=3" or "seed=2": a weather by its name, or the first one, with
// some of its numbers changed. Nothing if it is not of that form.
[[nodiscard]] std::optional<Weather> parse_weather(std::string_view text);
// The text that parse_weather makes it from again.
[[nodiscard]] std::string weather_text(const Weather& weather);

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
    // How much of it is no sheet but small towers in rows on a common level base; `mid_deep` is
    // then how high the highest reach.
    float mid_towers = 0.0F;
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
// How deep a sheet can be that begins at Place::base, if it would be `deep`: the boxes end
// somewhere.
[[nodiscard]] float sheet_that_fits(float base, float deep) noexcept;
// On a grid of kPlaces along each side, which repeats after kPlacesWide (m).
inline constexpr int kPlaces = 64;
inline constexpr float kPlacesWide = 655360.0F;
// Those of kAround.
[[nodiscard]] std::vector<Place> places(const Weather& weather);
[[nodiscard]] Place between(const Place& a, const Place& b, float part) noexcept;
// A place between those, `x` and `y` in the field (m).
[[nodiscard]] Place place_at(std::span<const Place> places, float x, float y) noexcept;
// Between which heights over the sky's base there may be any cloud where the map goes over from one
// of these places to the next (m); nothing if there is none at any of them.
[[nodiscard]] std::optional<std::array<float, 2>> cloudy(const Weather& weather,
                                                         std::span<const Place> places) noexcept;

// Up to which height over the sky's base smoke rises there (m): it is drawn before all clouds or
// after them, and so may not reach them. Where there are hardly any it goes on between them.
[[nodiscard]] float smoke_ends(const Weather& weather, const Place& place) noexcept;

// What is left on average of the light on the air under the low clouds, and under what lies above
// those: 1 all of it.
struct LightLeft {
    float under_low = 1.0F;
    float under_high = 1.0F;
    float again = 1.0F;  // how many times as bright it is between them: light goes to and fro
};
// What the air is like for an eye at a height above the ellipsoid (m): for the frame uniforms of
// the same names (shaders/shared.h).
struct Air {
    float4 mist;
    float4 shade;
};
// Both, for a place. `sun_height`: its sine.
struct AirOver {
    LightLeft left;
    Air air;
    float mid_takes = 0.0F;  // of the light, what middle clouds take from what lies under them
};
[[nodiscard]] AirOver air_over(const Weather& weather, const Place& place, float sun_height,
                               float eye) noexcept;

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

// --- Stirred air, for flat banks ------------------------------------------------------------
// Winter air under a lid VIPER_STIRRED_DEEP_M above the clouds' base, `up` metres above that, in g
// of water for each kg.
struct StillAir {
    float water;  // in it
    float holds;  // what it can hold, without cloud
};
[[nodiscard]] StillAir still_air(float up) noexcept;

// Eddies of one size, and the grid they are laid on: two cells to an eddy.
struct Eddies {
    float wide;   // m
    float drawn;  // how many times as long along the wind
    float flat;   // how high they are where the air lies still (m),
    float tall;   // and where clouds grow
    // Over that of eddies as wide as the largest masses, and how much of it is left where the air
    // lies still.
    float strength;
    float still;
    int along;   // cells of the grid along the wind,
    int across;  // across it,
    int layers;  // and in height
    float low;   // where it begins above the clouds' base (m),
    float high;  // and ends
    [[nodiscard]] float layer_m() const noexcept {
        return (high - low) / static_cast<float>(layers);
    }
};
// All sizes, the largest first; the last fills a grid of VIPER_STIRRED_SIZE cells along each side.
[[nodiscard]] std::vector<Eddies> eddy_sizes();
// Share of the sky where it is stirred most (clouds_weather_noise.glsl).
inline constexpr float kStirredGrowth = 0.35F;

// For each layer of their grid: x how strong the eddies are there on average (g/kg), y water in the
// air at rest, z what it can hold, w how much of x is left where the air lies still.
[[nodiscard]] std::vector<float4> eddy_air(const Eddies& eddies);

// An eddy `high` metres high changes the water by (middle - s) exp(-s / 2), s the square of the way
// from its middle over its size. The `middle` with which that adds up to nothing on its grid.
[[nodiscard]] float eddy_middle(float layer_m, float high) noexcept;

// How wet the wettest place in each of many columns is, over what the air holds: how much drier it
// has to be for only this share of them to hold cloud (g/kg).
[[nodiscard]] float dryness(std::vector<float> wettest, float share);

}  // namespace viper::render::clouds
