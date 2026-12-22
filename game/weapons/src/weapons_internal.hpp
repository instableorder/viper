// Shared by the weapons source files: the one-shot event helper, the
// degenerate-state speed floor, the one-shot direction draw, the launch
// velocity rule and the duration-to-ticks conversion. Not part of the public
// interface (the f16_internal.hpp pattern); only the weapons .cpp files
// include it, so the names live in viper::weapons for the call sites to find
// unqualified.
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
// ticks_for moved here in W10b P3: the seeker's Memory expiry and re-acquisition
// gate read the same tick convention as guidance's memory timer and the
// self-destruct timer, so the three cannot drift apart.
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
#include <limits>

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

// One convention for the loss timers and the seeker's Memory clock (review
// warning 7): a duration in seconds to whole ticks, and floored at zero. The
// memory timer used a plain float->uint64 cast, which is undefined for a
// negative value (the loader only checks finite, so a bad CSV reaches here)
// and truncated where the self-destruct timer compared
// sim::seconds(elapsed) >= limit, so the same number could give the two
// timers answers a tick apart. Both now compare whole ticks the same way;
// a zero or negative duration is zero ticks, "at once". The seeker (W10b P3)
// uses the same conversion for its Memory expiry and re-acquisition gate, so
// its Memory -> Off and guidance's memory-expiry ballistic agree on the tick.
//
// Two further guards (W09 P2, review minor): the product is rounded to the
// nearest tick rather than floored, so a duration the CSV author wrote
// (0.29 s) becomes the tick count they meant (116) instead of the floor of
// its binary product (0.29 * 400 is 115.999... -> 115); and a duration too
// large to cast is saturated rather than cast, because the loader checks
// only finite and the cast of a double >= 2^64 to uint64 is undefined. The
// cap sits a little below 2^64 so the +0.5 of the rounding cannot cross it;
// anything that high is "effectively never" either way.
inline std::uint64_t ticks_for(double seconds) noexcept {
    if (!(seconds > 0.0)) {
        return 0;
    }
    const double ticks = seconds * static_cast<double>(sim::kBaseRateHz);
    if (!(ticks < 1.8e19)) {  // 1.8e19 < 2^64 (1.8446...e19); saturate above it
        return std::numeric_limits<std::uint64_t>::max();
    }
    // Round to the nearest tick. The floor is stated explicitly rather than
    // left as a bare (uint64)(ticks + 0.5) cast, which clang-tidy's
    // incorrect-roundings check flags; std::floor is exact (DR-02).
    return static_cast<std::uint64_t>(std::floor(ticks + 0.5));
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
