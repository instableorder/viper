// Shared by the weapons source files: the one-shot event helper, the
// degenerate-state speed floor, the one-shot direction draw and the launch
// velocity rule. Not part of the public interface (the f16_internal.hpp
// pattern); only the weapons .cpp files include it, so the names live in
// viper::weapons for the call sites to find unqualified.
//
// The weapons.guidance and weapons.dynamics systems each published one-shot
// events, and a private copy of the helper in each kept them independent —
// but the two could drift (the W09 P1 review TODO). One definition here;
// both include it. kMinSpeed is the same floor guidance and the point-mass
// integrator use for a velocity direction in a degenerate state (a round at
// rest); one definition, so the floor cannot drift between them either.
// draw_unit_direction moved here in W09 P3 with the drift-direction draw it
// performs: spawn_munition draws it (the stream order is fixed before track
// noise shares the stream), and the guidance system no longer draws.
#pragma once

#include <viper/core/dmath.hpp>
#include <viper/core/pcg.hpp>
#include <viper/sim/ids.hpp>
#include <viper/sim/presentation.hpp>
#include <viper/sim/tick.hpp>
#include <viper/sim/vec.hpp>
#include <viper/weapons/munition.hpp>

#include <cmath>
#include <cstdint>

namespace viper::weapons {

// Below this a speed is "at rest" and the velocity direction is not defined:
// the divisions that need it are floored instead. Far below any physical
// value, so it only bites on a degenerate state, where the output is
// meaningless anyway and must merely stay finite.
inline constexpr double kMinSpeed = 1e-6;  // m/s, for the velocity direction

// The launch velocity rule (munition.hpp's LaunchState comment): the
// definition's launch kind adds eject_speed along a body axis — body down for
// Eject, body forward for GroundTube, nothing for Rail. One definition, shared
// by spawn_munition (the live spawn) and fly_out (the predictor): the two used
// to each carry a copy, and the W07 P1 review (S3) flagged the mirror as free
// to drift. The predictor must start from the state the live spawn produces,
// so the reproduction tests compare the same flight; sharing the rule makes
// that structural rather than a pair of copies kept in sync by hand.
inline sim::Vec3 launch_velocity(const WeaponDefinition& def, const LaunchState& launch) noexcept {
    sim::Vec3 velocity = launch.velocity;
    switch (def.limits.launch) {
        case LaunchKind::Eject:
            velocity += sim::rotate(launch.attitude, {0.0, 0.0, 1.0}) * def.limits.eject_speed;
            break;
        case LaunchKind::GroundTube:
            velocity += sim::rotate(launch.attitude, {1.0, 0.0, 0.0}) * def.limits.eject_speed;
            break;
        case LaunchKind::Rail: break;
    }
    return velocity;
}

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

// A uniform random unit direction from a munition's stream. Spherical
// coordinates: cos(phi) uniform in [-1, 1] and theta uniform in [0, 2pi)
// give a direction uniform on the sphere (Archimedes' hat-box theorem). The
// trig is core::dm (DR-02); the sqrt argument is floored at zero for the
// cos(phi) = +-1 edges. Deterministic from the seeded stream, so the draw
// replays and survives a snapshot. There is no rejection sampling and no
// fallback path: the hat-box draw is total as written, and the only guard is
// the sqrt argument floored at zero for the cos(phi) = +-1 edges (above).
//
// One caller today: spawn_munition draws the midcourse drift direction at
// spawn (owner decision, W09 P3 — the stream order is fixed before track
// noise shares it). W09 P2 drew it at midcourse entry instead; the draw is
// the same, only its place in the stream moved.
inline sim::Vec3 draw_unit_direction(core::Pcg32& rng) noexcept {
    const double theta = core::dm::kTwoPi * rng.next_double(0.0, 1.0);
    const double cos_phi = 1.0 - 2.0 * rng.next_double(0.0, 1.0);
    const double sin_sq = 1.0 - cos_phi * cos_phi;
    const double sin_phi = std::sqrt(sin_sq > 0.0 ? sin_sq : 0.0);
    return {sin_phi * core::dm::cos(theta), sin_phi * core::dm::sin(theta), cos_phi};
}

}  // namespace viper::weapons
