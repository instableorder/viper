// How an aircraft moves, as another pilot sees it.
#pragma once

#include <viper/sim/vec.hpp>
#include <viper/world/components.hpp>

namespace viper::ai {

struct Motion {  // ECEF
    sim::Vec3 ecef{};
    sim::Vec3 velocity{};
    sim::Vec3 acceleration{};
};

[[nodiscard]] inline Motion motion_of(const world::Kinematics& k) noexcept {
    return {k.ecef, k.velocity, k.acceleration};
}

}  // namespace viper::ai
