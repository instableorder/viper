// Laser: can a seeker see a designated spot.
#pragma once

#include <viper/sim/vec.hpp>
#include <viper/world/environment.hpp>

namespace viper::sensors {

// How far from the spot (m, toward each viewer) line of sight is tested, so a
// spot on the ground is not blocked by the ground it sits on.
inline constexpr double kSpotStandoff = 1.0;

// 0 if the spot cannot be seen: no line of sight on either leg, the seeker
// farther than max_range from the spot, or the spot more than field_of_view
// (half angle, rad) off the seeker's axis. Otherwise the product of the
// transmission of both legs.
[[nodiscard]] double laser_spot_visible(const world::Environment&, const sim::Vec3& designator_pos,
                                        const sim::Vec3& spot, const sim::Vec3& seeker_pos,
                                        double max_range, double field_of_view,
                                        const sim::Vec3& seeker_axis);

}  // namespace viper::sensors
