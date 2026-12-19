// Infrared: how much signal a source gives a seeker, and how much it needs.
#pragma once

#include <viper/sensors/geometry.hpp>

#include <array>

namespace viper::sim {
class World;
}

namespace viper::sensors {

struct IrParams {                  // per seeker, from weapon data
    double sensitivity = 0.0;      // signal needed to lock, game units
    double atmosphere_loss = 0.0;  // per km at sea-level density
    std::array<double, 7> ground_clutter{1, 1, 1, 1,
                                         1, 1, 1};  // threshold multiplier by SurfaceKind
    double sun_strength = 0.0;                      // signal of the sun when inside the view
    double sun_half_angle = 0.0;                    // rad
};

// Signal of one source at the sensor: (heat x aspect blend + skin_heat) x
// exp(-loss x path) / range^2, where path is the range scaled by the mean air
// density at both ends over sea-level density (in km), times the weather
// transmission. Zero without line of sight.
[[nodiscard]] double ir_signal(const world::Environment&, const IrParams&,
                               const world::Kinematics& sensor, const world::Kinematics& source,
                               const world::Signature&);

// Signal needed, given what is behind the source: the sensitivity, times the
// clutter multiplier of the surface the look ray meets behind the source.
[[nodiscard]] double ir_threshold(const world::Environment&, const IrParams&,
                                  const sim::Vec3& sensor, const Look&);

// Signal of the sun if it lies within sun_half_angle of the axis, else 0.
[[nodiscard]] double ir_sun(const world::Environment&, const sim::World&, const IrParams&,
                            const sim::Vec3& axis);

}  // namespace viper::sensors
