// The way from the jet to a steerpoint, and the bank that leads there. The HUD, the DED
// and whatever else guides the pilot read the same numbers.
//
// What a real F-16 shows is described in public sources, but not how much bank its cue
// asks for. These numbers are ours, chosen to agree with a public HUD tape (the test
// "steering: as on the tape"):
//   kBankPerDegree, kSteepestBank   the bank for how far the track is off the course
#pragma once

#include <viper/mission/route.hpp>
#include <viper/sim/vec.hpp>

namespace viper::mission {

inline constexpr double kBankPerDegree = 2.0;
inline constexpr double kSteepestBank = 55.0;  // degrees

struct Motion {
    sim::Vec3 ecef{};
    sim::Vec3 velocity{};   // relative to the Earth, ECEF axes, m/s
    sim::Quat attitude{};   // body -> ECEF
    double altitude = 0.0;  // m above the sea
};

struct Steering {
    double course_deg = 0.0;    // true, to the steerpoint
    double distance_nm = 0.0;   // over the ground
    double time_s = 0.0;        // at the ground speed of now; many hours at a stand
    double off_nose_deg = 0.0;  // where the steerpoint is, + right, -180 to 180
    // How much farther to roll right. It leads through upright, so it can be more than 180.
    double roll_deg = 0.0;
    sim::Vec3 ecef{};  // of the steerpoint, at its altitude
};

// The bank corrects the track over the ground, so it allows for the wind.
[[nodiscard]] Steering steer_to(const Steerpoint& to, const Motion& jet) noexcept;

}  // namespace viper::mission
