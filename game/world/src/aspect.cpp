#include <viper/core/dmath.hpp>
#include <viper/world/aspect.hpp>

#include <algorithm>

namespace viper::world {

std::array<double, 3> aspect_weights(const sim::Vec3& look_dir_ecef, const sim::Quat& attitude) {
    const sim::Vec3 nose = sim::rotate(attitude, {1.0, 0.0, 0.0});
    const double len = sim::norm(look_dir_ecef);
    if (!(len > 0.0)) {
        return {0.0, 1.0, 0.0};
    }
    // Angle between the nose and the direction from the entity back to the
    // sensor: 0 when the sensor is dead ahead of the nose.
    const double c = std::clamp(-sim::dot(look_dir_ecef, nose) / len, -1.0, 1.0);
    const double a = core::dm::acos(c);
    constexpr double kHalfPi = core::dm::kHalfPi;
    if (a <= kHalfPi) {
        const double t = a / kHalfPi;
        return {1.0 - t, t, 0.0};
    }
    const double t = (a - kHalfPi) / kHalfPi;
    return {0.0, 1.0 - t, t};
}

}  // namespace viper::world
