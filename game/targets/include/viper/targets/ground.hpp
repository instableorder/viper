// Static ground objects (W16): a target that sits on the terrain and does
// not move, so it has no component of its own and no stepping system.
#pragma once

#include <viper/sim/ecs.hpp>
#include <viper/sim/world.hpp>
#include <viper/world/environment.hpp>

#include <array>
#include <cstdint>

namespace viper::targets {

struct GroundSpawn {
    double lat_deg = 0.0;
    double lon_deg = 0.0;
    double size = 0.0;            // m, what an imaging seeker sees
    double heat = 0.0;            // contrast source, 0 = cold
    std::array<double, 3> rcs{};  // m^2, nose, beam, tail
    std::uint8_t hardness = 0;    // damage class
    std::uint8_t side = 0;
    double health = 100.0;
};

// Create an entity with Kinematics (level, nose north, at rest on the
// terrain), Signature (category Ground) and Health. The world components must
// be registered.
sim::Entity spawn_ground_object(sim::World& world, const world::Environment& env,
                                const GroundSpawn& spawn);

}  // namespace viper::targets
