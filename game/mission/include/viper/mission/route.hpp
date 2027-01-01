// A route: up to 25 steerpoints, and the text file they are kept in.
//
//   # Viper route, format 1
//   steerpoint 36.2274 -115.046 alt=1870 name=NELLIS
//   steerpoint 36.5 -114.9 alt=12000 speed=350 name=DEPART
//   steerpoint 36.97 -116.6 alt=14000 time=18:50:00 kind=target name=TARGET
//
// Latitude and longitude in degrees, north and east positive; `alt` in feet above the
// sea. The first steerpoint is where the route begins. The others may have either
//   speed=KNOTS      over the ground, on the way to it
//   time=HH:MM[:SS]  UTC, to be there
// and `kind` is turn (the default), initial or target. Values with spaces are quoted.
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

struct RouteError {
    int line = 0;
    std::string message;
};

// Lines with errors are reported and left out. True if there were none.
[[nodiscard]] bool parse_route(std::string_view text, Route& out, std::vector<RouteError>& errors);
// The route in a file. Nullopt if there is anything wrong with it or no steerpoint in it;
// `error` then says what, a line of text for each, with the file and the line in it.
[[nodiscard]] std::optional<Route> load_route(const std::filesystem::path& file,
                                              std::string& error);
// parse_route(format_route(r)) gives r.
[[nodiscard]] std::string format_route(const Route& route);

// Changes what a word of the file says: `key` is alt, speed, time, kind or name. Without a value,
// speed and time are taken away; each of them takes the place of the other. If something is wrong
// with the value, it says what and changes nothing.
[[nodiscard]] std::string set_value(Steerpoint& s, std::string_view key, std::string_view value);

// "18:50:00", for seconds of the day; what goes beyond a day is cut off.
[[nodiscard]] std::string clock_text(double seconds);

}  // namespace viper::mission
