#include <viper/core/dmath.hpp>
#include <viper/sensors/laser.hpp>

#include <algorithm>

namespace viper::sensors {

double laser_spot_visible(const world::Environment& env, const sim::Vec3& designator_pos,
                          const sim::Vec3& spot, const sim::Vec3& seeker_pos, double max_range,
                          double field_of_view, const sim::Vec3& seeker_axis) {
    const sim::Vec3 to_spot = spot - seeker_pos;
    const double range = sim::norm(to_spot);
    const double an = sim::norm(seeker_axis);
    if (range > max_range || !(an > 0.0)) {
        return 0.0;
    }
    if (range > 0.0) {
        const double c = std::clamp(sim::dot(seeker_axis / an, to_spot / range), -1.0, 1.0);
        if (core::dm::acos(c) > field_of_view) {
            return 0.0;
        }
    }
    // Test line of sight to a point kSpotStandoff short of the spot on each leg,
    // so a spot lying on the surface is not rejected for sitting at its edge.
    const auto leg_clear = [&](const sim::Vec3& viewer) {
        const sim::Vec3 d = viewer - spot;
        const double n = sim::norm(d);
        const sim::Vec3 end = n > kSpotStandoff ? spot + d * (kSpotStandoff / n) : spot;
        return env.line_of_sight(viewer, end);
    };
    if (!leg_clear(designator_pos) || !leg_clear(seeker_pos)) {
        return 0.0;
    }
    return env.transmission(designator_pos, spot, world::Band::Infrared) *
           env.transmission(spot, seeker_pos, world::Band::Infrared);
}

}  // namespace viper::sensors
