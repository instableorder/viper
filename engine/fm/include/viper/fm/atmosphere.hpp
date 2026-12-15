// International Standard Atmosphere (ISO 2533 / US Standard Atmosphere 1976)
// to 47 km geopotential altitude, with a constant wind for M3.
//
// Uses only the deterministic functions from core::dm (DR-02).
#pragma once

#include <viper/sim/vec.hpp>

namespace viper::fm {

inline constexpr double kG0 = 9.80665;      // standard gravity, m/s^2
inline constexpr double kRAir = 287.05287;  // specific gas constant of dry air, J/(kg K)
inline constexpr double kGammaAir = 1.4;
inline constexpr double kSeaLevelPressure = 101325.0;
inline constexpr double kSeaLevelTemperature = 288.15;
inline constexpr double kSeaLevelDensity = 1.225;

struct Air {
    double temperature;  // K
    double pressure;     // Pa
    double density;      // kg/m^3
    double sound_speed;  // m/s
};

// Geopotential altitude (m) from geometric height above mean sea level.
[[nodiscard]] double geopotential_altitude(double geometric_height) noexcept;

// ISA at a geometric height above mean sea level, with an optional offset of
// the whole temperature profile (ISA + dT; pressure keeps the standard profile).
[[nodiscard]] Air isa(double geometric_height, double delta_temperature = 0.0) noexcept;

// Air mass state used by the flight model: ISA plus a wind that is constant
// in the local north-east-down frame (m/s, the direction the air moves to).
struct Atmosphere {
    double delta_temperature = 0.0;
    sim::Vec3 wind_ned{};
};

}  // namespace viper::fm
