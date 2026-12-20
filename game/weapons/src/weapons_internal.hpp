// Shared by the weapons source files: the one-shot event helper and the
// degenerate-state speed floor. Not part of the public interface (the
// f16_internal.hpp pattern); only the weapons .cpp files include it, so the
// two names live in viper::weapons for the call sites to find unqualified.
//
// The weapons.guidance and weapons.dynamics systems each published one-shot
// events, and a private copy of the helper in each kept them independent —
// but the two could drift (the W09 P1 review TODO). One definition here;
// both include it. kMinSpeed is the same floor guidance and the point-mass
// integrator use for a velocity direction in a degenerate state (a round at
// rest); one definition, so the floor cannot drift between them either.
#pragma once

#include <viper/sim/ids.hpp>
#include <viper/sim/presentation.hpp>
#include <viper/sim/tick.hpp>
#include <viper/sim/vec.hpp>
#include <viper/weapons/munition.hpp>

#include <cstdint>

namespace viper::weapons {

// Below this a speed is "at rest" and the velocity direction is not defined:
// the divisions that need it are floored instead. Far below any physical
// value, so it only bites on a degenerate state, where the output is
// meaningless anyway and must merely stay finite.
inline constexpr double kMinSpeed = 1e-6;  // m/s, for the velocity direction

// One-shot events leave the tick the step publishes (the sim::published_tick
// convention): a Launch or Destroyed published during a step is seen by the
// next step, and inside a command by the step in progress.
inline void emit(sim::EventBuffer* sink, const sim::World& world, sim::SimId id, std::uint16_t type,
                 sim::EventKind kind, const sim::Vec3& ecef, const sim::Vec3& velocity,
                 double size) {
    if (sink != nullptr) {
        sink->push({sim::published_tick(world.tick()), kind, id.value, munition_kind(type), ecef,
                    velocity, size});
    }
}

}  // namespace viper::weapons
