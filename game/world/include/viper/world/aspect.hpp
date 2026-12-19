// Aspect: which side of an entity a sensor sees.
#pragma once

#include <viper/sim/vec.hpp>

#include <array>

namespace viper::world {

// Weights (nose, beam, tail) summing to 1 for a sensor looking along
// look_dir_ecef (from the sensor towards the entity) at an entity with the
// given attitude (body -> ECEF, x forward). The aspect angle is measured from
// the nose: looking at the nose head-on (look direction opposite to the body
// x axis) is all nose, looking along it (at the tail) is all tail, and
// square-on is all beam. The weights are linear in the angle, so 45 degrees
// off the nose is half nose, half beam.
[[nodiscard]] std::array<double, 3> aspect_weights(const sim::Vec3& look_dir_ecef,
                                                   const sim::Quat& attitude);

// The weighted sum of a three-valued signature (nose, beam, tail).
[[nodiscard]] constexpr double blend(const std::array<double, 3>& values,
                                     const std::array<double, 3>& weights) noexcept {
    return values[0] * weights[0] + values[1] * weights[1] + values[2] * weights[2];
}

}  // namespace viper::world
