// Where a jet is on the straight way between two steerpoints, and when to turn off it.
#pragma once

#include <viper/sim/vec.hpp>

namespace viper::ai {

struct Place {  // on the ground
    double lat_deg = 0.0;
    double lon_deg = 0.0;
};

// At sea level, ECEF.
[[nodiscard]] sim::Vec3 ecef_of(const Place& place) noexcept;

struct OnLeg {
    double course = 0.0;      // rad true, of the leg where the jet is abeam
    double end_course = 0.0;  // the same at its end
    double across = 0.0;      // m, right of it is positive
    double left = 0.0;        // m along it to its end; negative behind that
    double length = 0.0;      // m
};

// A leg between two steerpoints at the same place is flown, wherever the jet is.
[[nodiscard]] OnLeg on_leg(const sim::Vec3& ecef, const Place& from, const Place& to) noexcept;

// How far before a steerpoint to begin the turn by `angle` (rad) onto the next leg, m. It leads
// onto that leg without overshooting, unless it would pass the steerpoint farther away than
// `cut`: then it begins later.
[[nodiscard]] double turn_lead(double angle, double radius, double cut) noexcept;

}  // namespace viper::ai
