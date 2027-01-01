// A plan: a route of up to 25 steerpoints and what the flight begins with, and the text file it
// is kept in.
//
//   # Viper route, format 1
//   flight takeoff=18:30:00 wind=310/20 stores=-,kestrel,-,-,-,-,-,kestrel,-
//   steerpoint 36.2274 -115.046 alt=1870 name=NELLIS
//   steerpoint 36.5 -114.9 alt=12000 speed=350 name=DEPART
//   steerpoint 36.97 -116.6 alt=14000 time=18:50:00 kind=target name=TARGET
//
// Latitude and longitude in degrees, north and east positive; `alt` in feet above the
// sea. The first steerpoint is where the route begins. The others may have either
//   speed=KNOTS      over the ground, on the way to it
//   time=HH:MM[:SS]  UTC, to be there
// and `kind` is turn (the default), initial or target. Values with spaces are quoted.
//
// The line `flight` can be left out, and so can each of its values: the time of the take-off, UTC;
// where the wind comes from, degrees true, and its knots; what hangs on stations 1 to 9
// (fm::parse_loadout(), which says whether it can).
#pragma once

#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace viper::mission {

inline constexpr std::size_t kMostSteerpoints = 25;
inline constexpr double kHighestFt = 50'000.0;

struct Steerpoint {
    enum class Kind : std::uint8_t { Turn, Initial, Target };

    double lat_deg = 0.0;
    double lon_deg = 0.0;
    double altitude_ft = 0.0;
    std::optional<double> speed_kt;
    std::optional<int> time_s;  // of the day
    Kind kind = Kind::Turn;
    std::string name;

    friend bool operator==(const Steerpoint&, const Steerpoint&) = default;
};

using Route = std::vector<Steerpoint>;

struct Wind {
    double from_deg = 0.0;
    double knots = 0.0;

    friend bool operator==(const Wind&, const Wind&) = default;
};

// What a flight begins with. Nullopt: the plan does not say.
struct Flight {
    std::optional<int> takeoff_s;  // of the day
    std::optional<Wind> wind;
    std::optional<std::string> stores;

    friend bool operator==(const Flight&, const Flight&) = default;
};

struct Plan {
    Route route;  // the first steerpoint is where one takes off
    Flight flight;

    friend bool operator==(const Plan&, const Plan&) = default;
};

struct RouteError {
    int line = 0;
    std::string message;
};

// Lines with errors are reported and left out. True if there were none.
[[nodiscard]] bool parse_plan(std::string_view text, Plan& out, std::vector<RouteError>& errors);
// The plan in a file. Nullopt if there is anything wrong with it or no steerpoint in it;
// `error` then says what, a line of text for each, with the file and the line in it.
[[nodiscard]] std::optional<Plan> load_plan(const std::filesystem::path& file, std::string& error);
// parse_plan(format_plan(p)) gives p.
[[nodiscard]] std::string format_plan(const Plan& plan);

// Changes what a word of the file says: `key` is alt, speed, time, kind or name. Without a value,
// speed and time are taken away; each of them takes the place of the other. If something is wrong
// with the value, it says what and changes nothing.
[[nodiscard]] std::string set_value(Steerpoint& s, std::string_view key, std::string_view value);
// The same for takeoff, wind and stores. Without a value, or with `calm`, there is no wind.
[[nodiscard]] std::string set_value(Flight& f, std::string_view key, std::string_view value);

// "18:50:00", for seconds of the day; what goes beyond a day is cut off.
[[nodiscard]] std::string clock_text(double seconds);

}  // namespace viper::mission
