// Position of the sun (M5: sky and lighting; later sensors and IR).
//
// The low-precision solar coordinates of the Astronomical Almanac (good to
// about 0.01 deg between 1950 and 2050), with the Greenwich mean sidereal
// time to turn them into ECEF. Polar motion, nutation and the difference
// between UT1 and UTC are ignored: together well under 0.01 deg here.
#pragma once

#include <viper/core/dmath.hpp>
#include <viper/sim/vec.hpp>

#include <charconv>
#include <cmath>
#include <cstdint>
#include <optional>
#include <string>
#include <string_view>

namespace viper::sim {

// Days since J2000.0 (2000-01-01 12:00 UTC) for a UTC date and time.
[[nodiscard]] constexpr double days_since_j2000(int year, int month, int day,
                                                double hours) noexcept {
    // Julian day number of the civil date (Fliegel and Van Flandern).
    const std::int64_t a = (14 - month) / 12;
    const std::int64_t y = year + 4800 - a;
    const std::int64_t m = month + 12 * a - 3;
    const std::int64_t jdn = day + (153 * m + 2) / 5 + 365 * y + y / 4 - y / 100 + y / 400 - 32045;
    // jdn starts at noon; J2000.0 is JD 2451545.0.
    return static_cast<double>(jdn - 2451545) + (hours - 12.0) / 24.0;
}

// Days since J2000.0 parsed from "YYYY-MM-DDTHH:MM" or "...:SS" (UTC; a space may stand
// for the T); nullopt if malformed.
[[nodiscard]] inline std::optional<double> parse_utc_days(std::string_view t) noexcept {
    const auto number = [](std::string_view s, int& out) {
        const auto r = std::from_chars(s.data(), s.data() + s.size(), out);
        return r.ec == std::errc{} && r.ptr == s.data() + s.size();
    };
    int seconds = 0;
    if (t.size() == 19 && t[16] == ':' && number(t.substr(17), seconds) && seconds >= 0 &&
        seconds < 60) {
        t = t.substr(0, 16);
    }
    if (t.size() != 16 || t[4] != '-' || t[7] != '-' || (t[10] != 'T' && t[10] != ' ') ||
        t[13] != ':') {
        return std::nullopt;
    }
    int y = 0, mo = 0, d = 0, h = 0, mi = 0;
    if (!number(t.substr(0, 4), y) || !number(t.substr(5, 2), mo) || !number(t.substr(8, 2), d) ||
        !number(t.substr(11, 2), h) || !number(t.substr(14, 2), mi) || mo < 1 || mo > 12 || d < 1 ||
        d > 31 || h < 0 || h > 23 || mi < 0 || mi > 59) {
        return std::nullopt;
    }
    return days_since_j2000(y, mo, d, h + mi / 60.0 + seconds / 3600.0);
}

// The other way round: "YYYY-MM-DDTHH:MM:SSZ", to the nearest second.
[[nodiscard]] std::string utc_text(double days);

// Unit vector from the Earth's centre to the sun, in ECEF axes.
[[nodiscard]] inline Vec3 sun_direction_ecef(double days) noexcept {
    constexpr double kDeg = 3.14159265358979323846 / 180.0;
    const double L = std::fmod(280.460 + 0.9856474 * days, 360.0);
    const double g = std::fmod(357.528 + 0.9856003 * days, 360.0) * kDeg;
    const double lambda = (L + 1.915 * core::dm::sin(g) + 0.020 * core::dm::sin(2.0 * g)) * kDeg;
    const double eps = (23.439 - 0.0000004 * days) * kDeg;
    // Equatorial (inertial) direction.
    const double x = core::dm::cos(lambda);
    const double y = core::dm::cos(eps) * core::dm::sin(lambda);
    const double z = core::dm::sin(eps) * core::dm::sin(lambda);
    // Rotate by the Greenwich mean sidereal time into ECEF.
    const double gmst = std::fmod(280.46061837 + 360.98564736629 * days, 360.0) * kDeg;
    const double c = core::dm::cos(gmst);
    const double s = core::dm::sin(gmst);
    return {x * c + y * s, -x * s + y * c, z};
}

}  // namespace viper::sim
