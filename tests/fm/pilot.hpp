// Scripted pilot for flight-model tests: small PD loops that fly the F-16
// through the acceptance manoeuvres and the regression flight. They act
// only on the normalized controls, like a person on the stick would.
#pragma once

#include <viper/fm/f16.hpp>

#include <algorithm>
#include <cmath>
#include <filesystem>

namespace viper::fmtest {

inline std::filesystem::path data_fm() {
    return std::filesystem::path(VIPER_DATA_DIR) / "fm";
}

inline constexpr double kDeg = 57.29577951308232;
inline constexpr double kKt = 0.514444;  // m/s per knot
// Nellis AFB, runway 03L threshold area (approximate), elevation 570 m.
inline constexpr double kNellisLat = 36.2236 / kDeg;
inline constexpr double kNellisLon = -115.0525 / kDeg;
inline constexpr double kNellisElevation = 570.0;
inline constexpr double kRunwayHeading = 28.0 / kDeg;

[[nodiscard]] inline double wrap_pi(double a) {
    while (a > 3.141592653589793) {
        a -= 2.0 * 3.141592653589793;
    }
    while (a < -3.141592653589793) {
        a += 2.0 * 3.141592653589793;
    }
    return a;
}

// Bank-angle hold: roll stick from bank error and roll rate.
[[nodiscard]] inline double roll_to(const fm::FlightData& fd, double bank) {
    const double err = wrap_pi(bank - fd.roll);
    return std::clamp(2.0 * err - 0.01 * fd.rates_dps.x, -1.0, 1.0);
}

// Stick force for an incremental g command: the inverse of the pitch
// command gradient of TP-1538 figure 62(e) (data/fm/tp1538/flcs_pitch_gradient.csv).
[[nodiscard]] inline double stick_for_g(double dn) {
    double force = 0.0;
    if (dn >= 0.0) {
        force = dn <= 0.4 ? 9.0 + dn / 0.4 * 24.0 : 33.0 + (dn - 0.4) * 147.0 / 10.1;
    } else {
        force = dn >= -0.9 ? -9.0 + dn / 0.9 * 23.0 : -32.0 + (dn + 0.9) * 48.0 / 3.1;
    }
    const double stick =
        force >= 0.0 ? force / fm::F16Flcs::kPitchForceAft : force / fm::F16Flcs::kPitchForceFwd;
    return std::clamp(stick, -1.0, 1.0);
}

// Pitch stick to fly a flight-path angle (rad). The FLCS is a g command
// system, so the outer loop asks for the normal load factor that bends the
// path toward the target.
[[nodiscard]] inline double pitch_for_gamma(const fm::FlightData& fd, double gamma) {
    const double v = std::max(fd.tas, 30.0);
    const double gam = std::asin(std::clamp(fd.vertical_speed / v, -1.0, 1.0));
    const double n =
        (std::cos(gam) + v / 9.81 * 0.4 * (gamma - gam)) / std::max(std::cos(fd.roll), 0.2);
    return stick_for_g(std::clamp(n, -0.5, 8.5) - 1.0);
}

// Altitude hold through a flight-path command. The gain is divided by the
// true airspeed so the altitude loop keeps a time constant of about 7 s at
// every speed (slower than the flight-path loop it drives).
[[nodiscard]] inline double pitch_for_altitude(const fm::FlightData& fd, double altitude) {
    const double gamma =
        std::clamp((altitude - fd.altitude) * 0.15 / std::max(fd.tas, 50.0), -0.25, 0.25);
    return pitch_for_gamma(fd, gamma);
}

// Heading hold through bank.
[[nodiscard]] inline double bank_for_heading(const fm::FlightData& fd, double heading,
                                             double max_bank) {
    return std::clamp(2.0 * wrap_pi(heading - fd.heading), -max_bank, max_bank);
}

}  // namespace viper::fmtest
