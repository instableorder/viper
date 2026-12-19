// How a source sits as seen from a sensor: direction, range, rates, and
// whether there is ground behind it.
#pragma once

#include <viper/sim/vec.hpp>
#include <viper/world/components.hpp>
#include <viper/world/environment.hpp>

namespace viper::sensors {

struct Look {                    // sensor -> source
    sim::Vec3 direction{};       // unit, ECEF (the sensor's axis if the range is zero)
    double range = 0.0;          // m
    double closing = 0.0;        // m/s, positive when range shrinks
    double off_boresight = 0.0;  // rad, from the sensor's axis
    sim::Vec3 los_rate{};        // rad/s, ECEF, perpendicular to direction
};

// Axis need not be a unit vector.
[[nodiscard]] Look look(const world::Kinematics& sensor, const sim::Vec3& axis_ecef,
                        const world::Kinematics& source);

// How far past the source the infrared seeker looks for ground, m.
inline constexpr double kBehindDistance = 5000.0;

// The point where the ray from the sensor, extended past the source by
// `beyond` metres, first meets the surface. False if it never does.
// The hit is found by bisection over line-of-sight tests, so over terrain that
// rises and falls along the ray (a ridge) it is approximate and may land past
// the ridge. Cost: one line-of-sight call for the whole ray plus 24 for the
// bisection (about 0.3 mm over 5 km); on FlatGround each is cheap, on the
// terrain service each is a raycast.
[[nodiscard]] bool ground_hit(const world::Environment&, const sim::Vec3& sensor, const Look&,
                              double beyond, sim::Vec3& hit);

// Is ground visible behind the source along the look direction? True if the
// ray from the sensor, extended past the source by `beyond` metres, meets the
// surface.
[[nodiscard]] bool ground_behind(const world::Environment&, const sim::Vec3& sensor, const Look&,
                                 double beyond);

// Speed of the source along the look direction, measured over the ground
// (kinematics velocities are relative to the Earth).
[[nodiscard]] double radial_ground_speed(const world::Kinematics& source,
                                         const sim::Vec3& look_dir);

}  // namespace viper::sensors
