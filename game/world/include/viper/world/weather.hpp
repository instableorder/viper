// The weather of a theatre as a function of place and time: lows cross it with their fronts, highs
// lie between them, and the sun makes heaps and storms of the air by day.
//
// Nothing is simulated step by step and nothing is kept. The same seed gives the same weather for
// any time, asked for in any order: hours may be skipped between missions, a save needs no more
// than the seed, and a forecast is the same question for later, answered with doubts (expected()).
// What is usual where and when is a climate, a table for each theatre (data/climate).
//
// Meteorology in broad strokes, for a game: it should look and feel right on a map and at an
// airfield over weeks, not forecast anything.
#pragma once

#include <array>
#include <cstdint>
#include <filesystem>
#include <string>
#include <vector>

namespace viper::world {

// What is usual in a theatre in the middle of each season.
struct Climate {
    using Seasons =
        std::array<double, 4>;  // winter, spring, summer, autumn (of the northern hemisphere)

    // The airfield the numbers are of.
    double latitude = 0.0;  // degrees
    double longitude = 0.0;
    double elevation = 0.0;  // m
    // Showers and patches of cloud drift this way (m/s to the east and the north), all the year.
    double drift_east = 0.0;
    double drift_north = 0.0;
    double sea =
        0.0;  // 1: an island, whose air is as moist as the sea and changes little by day; 0: inland

    Seasons temperature{};  // mean over the day, degrees C
    Seasons day_swing{};    // from there to the afternoon of a clear day
    Seasons dew_spread{};   // of an ordinary afternoon, temperature less dew point
    Seasons sight{};        // how far one sees in ordinary air, km
    Seasons pressure{};     // at sea level, hPa
    Seasons unrest{};       // how much that wanders without any low, hPa
    Seasons jet{};          // wind from the west 10 km up, m/s

    Seasons lows{};       // that pass in a month
    Seasons low_depth{};  // hPa
    Seasons
        low_track{};  // how far to the left of the airfield their middle passes, as they move (km),
    Seasons low_spread{};   // and by how much that varies
    Seasons low_heading{};  // where they move to, degrees true
    Seasons low_speed{};    // km/h
    Seasons low_moist{};    // 0: their fronts bring cloud at most .. 1: rain for hours

    Seasons heaps{};       // how easily the sun makes cumulus, 0..1
    Seasons thunder{};     // share of days with air that is moist and unstable enough for storms
    Seasons showers{};     // how showery cold air is behind a front, 0..1
    Seasons stratus{};     // share of the time between lows under low sheets of cloud
    Seasons veils{};       // share of the time with cirrus that belongs to no front
    Seasons fog{};         // share of calm nights (inland) or of the time (sea) with fog
    Seasons sheet_base{};  // of low sheets of cloud over the ground, m

    // Throws std::runtime_error (path and reason) if the file is missing, or a row.
    [[nodiscard]] static Climate load(const std::filesystem::path& csv);
};

// One storey of cloud. The low one says where cumulus would begin also if there are none (`cover`
// 0): haze goes by that.
struct CloudLayer {
    double cover = 0.0;  // share of the sky, 0..1
    double base = 0.0;   // m above sea level
    double top = 0.0;
    double heaped = 0.0;  // 0: sheets .. 1: cumulus and towers
};

struct Weather {
    CloudLayer low;
    CloudLayer middle;
    CloudLayer high;
    double rain = 0.0;         // mm of water in an hour; snow if it is cold
    double showers = 0.0;      // how likely there is a shower or storm at any place around, 0..1
    double storm = 0.0;        // thunder and what comes with it, here: 0..1
    double sight = 0.0;        // visibility at the ground, km
    double pressure = 0.0;     // at sea level, hPa
    double temperature = 0.0;  // at the height of the climate's airfield, degrees C
    double dew_point = 0.0;
    std::array<double, 2> wind{};   // at the ground, towards east and north (m/s)
    std::array<double, 2> aloft{};  // 10 km up
    double gusts = 0.0;             // m/s, at least the wind's speed

    // The wind at a height above the ground, between those two.
    [[nodiscard]] std::array<double, 2> wind_at(double height_m) const noexcept;
    // Height above sea level of the lowest layer that covers more than half of the sky (m); 1e9 if
    // none does.
    [[nodiscard]] double ceiling() const noexcept;
};

class WeatherModel {
public:
    // `lively`: 1 is the climate as it is, 2 has about twice as much weather in it, 0.5 half as
    // much.
    WeatherModel(Climate climate, std::uint64_t seed, double lively = 1.0) noexcept;

    // At a place (degrees) and a time (UTC days since J2000.0, world::sim_days).
    [[nodiscard]] Weather at(double latitude, double longitude, double days) const;
    // The same as it is expected at the time `issued`: fronts come some hours earlier or later, the
    // more so the farther ahead, and showers are only a chance.
    [[nodiscard]] Weather expected(double issued, double latitude, double longitude,
                                   double days) const;

    // For a map: lines of places (degrees, latitude and longitude) along each front there is at
    // that time.
    struct Front {
        enum class Kind : std::uint8_t { Warm, Cold, Occluded };
        Kind kind = Kind::Warm;
        double strength = 0.0;  // 0..1
        std::vector<std::array<double, 2>> line;
    };
    [[nodiscard]] std::vector<Front> fronts(double days) const;

    [[nodiscard]] const Climate& climate() const noexcept { return climate_; }

private:
    struct Low;
    struct InLow;
    struct Air;
    struct Doubt;
    [[nodiscard]] double season(const Climate::Seasons& of, double days) const noexcept;
    [[nodiscard]] std::vector<Low> lows_around(double days, const Doubt& doubt) const;
    [[nodiscard]] InLow place_in(const Low& low, double x, double y, double days) const noexcept;
    [[nodiscard]] double pressure_at(const std::vector<Low>& lows, double x, double y, double days,
                                     const Doubt& doubt) const noexcept;
    [[nodiscard]] Air air_at(const std::vector<Low>& lows, double x, double y, double days,
                             const Doubt& doubt) const noexcept;
    [[nodiscard]] Weather weather_at(double latitude, double longitude, double days,
                                     const Doubt& doubt) const;
    [[nodiscard]] double noise(double x, double y, double days, double wide_km, double long_days,
                               std::uint32_t purpose, const Doubt& doubt) const noexcept;

    Climate climate_;
    std::uint64_t seed_;
    double lively_;
};

}  // namespace viper::world
