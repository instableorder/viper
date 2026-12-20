// The guidance system: the phase machine, the P1 law (proportional
// navigation) and the LostTarget self-destruct. See guidance.hpp.
#include <viper/core/profile.hpp>
#include <viper/sim/tick.hpp>
#include <viper/weapons/guidance.hpp>

#include <limits>

namespace viper::weapons {
namespace {

// Floors for the divisions the plan leaves open. They sit far below any
// physical value, so they only bite on a degenerate state (no track, a round
// at rest); there the output is meaningless anyway and must stay finite.
constexpr double kMinSpeed = 1e-6;  // m/s, for the velocity direction
constexpr double kMinLos = 1e-9;    // los norm, for the unit los

// The munition_system.cpp copy: one-shot events leave the tick the step
// publishes (sim::published_tick convention). A private copy keeps this
// file independent of the dynamics system. TODO (P2): the two copies
// (emit, kMinSpeed) should come from one shared internal header before
// they drift; left for P2 because it touches both systems.
void emit(sim::EventBuffer* sink, const sim::World& world, sim::SimId id, std::uint16_t type,
          sim::EventKind kind, const sim::Vec3& ecef, const sim::Vec3& velocity, double size) {
    if (sink != nullptr) {
        sink->push({sim::published_tick(world.tick()), kind, id.value, munition_kind(type), ecef,
                    velocity, size});
    }
}

// One convention for both loss timers (review warning 7): a duration in
// seconds to whole ticks, and floored at zero. The memory timer used a
// plain float->uint64 cast, which is undefined for a negative value (the
// loader only checks finite, so a bad CSV reaches here) and truncated where
// the self-destruct timer compared sim::seconds(elapsed) >= limit, so the
// same number could give the two timers answers a tick apart. Both now
// compare whole ticks the same way; a zero or negative duration is zero
// ticks, "at once".
//
// Two further guards (W09 P2, review minor): the product is rounded to the
// nearest tick rather than floored, so a duration the CSV author wrote
// (0.29 s) becomes the tick count they meant (116) instead of the floor of
// its binary product (0.29 * 400 is 115.999... -> 115); and a duration too
// large to cast is saturated rather than cast, because the loader checks
// only finite and the cast of a double >= 2^64 to uint64 is undefined. The
// cap sits a little below 2^64 so the +0.5 of the rounding cannot cross it;
// anything that high is "effectively never" either way.
std::uint64_t ticks_for(double seconds) noexcept {
    if (!(seconds > 0.0)) {
        return 0;
    }
    const double ticks = seconds * static_cast<double>(sim::kBaseRateHz);
    if (!(ticks < 1.8e19)) {  // 1.8e19 < 2^64 (1.8446...e19); saturate above it
        return std::numeric_limits<std::uint64_t>::max();
    }
    return static_cast<std::uint64_t>(ticks + 0.5);
}

}  // namespace

sim::Vec3 pronav_accel(const Guidance& guidance, const MunitionSeeker& track,
                       const sim::Vec3& velocity, const sim::Vec3& down) noexcept {
    const double los_norm = sim::norm(track.los);
    if (los_norm < kMinLos) {
        return {};  // no valid hold: nothing to steer on
    }
    const sim::Vec3 los = track.los * (1.0 / los_norm);
    // The closing speed: the seeker's when it knows one (>= 0); a passive
    // seeker's unknown closing (and a target pulling away, which the plan
    // folds into the same sign) falls back to the munition's own speed. No
    // floor: the law has no division by it.
    const double vc = track.closing >= 0.0 ? track.closing : sim::norm(velocity);
    // a = nav_gain * Vc * (los_rate x los): perpendicular to the line of
    // sight, proportional to its rotation and to the closing speed.
    sim::Vec3 a = (guidance.nav_gain * vc) * sim::cross(track.los_rate, los);
    if (guidance.gravity_compensation) {
        // g0 against the component of gravity perpendicular to the velocity:
        // what holds a level flight path when the law has nothing to turn on.
        const double speed = sim::norm(velocity);
        if (speed > kMinSpeed) {
            const sim::Vec3 grav = down * fm::kG0;
            const sim::Vec3 g_perp = grav - velocity * (sim::dot(grav, velocity) / (speed * speed));
            a = a - g_perp;
        }
    }
    if (guidance.target_accel_term) {
        // nav_gain/2 times the estimated target acceleration, perpendicular
        // to the line of sight (the seeker's estimate; zero when it has none).
        const sim::Vec3 at_perp = track.target_accel - los * sim::dot(track.target_accel, los);
        a = a + (0.5 * guidance.nav_gain) * at_perp;
    }
    return a;
}

double g_ramp_factor(double age, double unlock_time, double g_ramp_time) noexcept {
    // The same unlock comparison the phase machine's command gate uses, so
    // the command and the limit ramp agree on the timing to the tick.
    if (age < unlock_time) {
        return 0.0;
    }
    if (g_ramp_time <= 0.0) {
        return 1.0;  // a zero ramp time means full at once
    }
    const double t = (age - unlock_time) / g_ramp_time;
    return t < 1.0 ? t : 1.0;
}

GuidanceSystem::GuidanceSystem(sim::World& world, const world::Environment& env,
                               const WeaponLibrary& library)
    : env_(env), library_(library) {
    register_components(world.ecs());
    world.add_system(sim::RateGroup::Physics, "weapons.guidance", [this](sim::World& w) {
        VIPER_PROFILE_ZONE("weapons.guidance");
        step(w);
    });
}

void GuidanceSystem::step(sim::World& world) {
    const sim::Tick now = world.tick();
    sim::Ecs& ecs = world.ecs();
    // Every munition has Kinematics and Signature (spawn_munition creates
    // them together), so the self-destruct can end the flight and zero the
    // kinematics acceleration in the same pass.
    ecs.each<MunitionBody, MunitionGuidance, world::Kinematics, world::Signature>(
        [&](sim::Entity e, MunitionBody& b, MunitionGuidance& g, world::Kinematics& kin,
            world::Signature& sig) {
            if (b.phase == phase::kDead || b.phase == phase::kAttached) {
                return;
            }
            // Throws for a type the library lacks (see the class comment).
            const WeaponDefinition& def = library_[b.type];
            const bool has_seeker = ecs.has<MunitionSeeker>(e);
            const MunitionSeeker* sk = has_seeker ? &ecs.get<MunitionSeeker>(e) : nullptr;

            // Phase machine. Ballistic entry, per the plan: the seeker in
            // Memory past memory_time, or Off with no aim point. Spawn gives
            // every guided round a seeker in Search (owner decision, W09), so
            // a round whose seeker never acquires never goes ballistic; the
            // null guard stays for a world built without spawn_munition.
            // TODO (P2, review minor): has_aim treats a zero aim_point as
            // "none" — an untested P2 design decision made in passing;
            // confirm or replace it (e.g. with last_support_tick) when
            // Midcourse lands and something writes aim_point.
            const bool has_aim = sim::norm_squared(g.aim_point) > 0.0;
            bool ballistic = false;
            sim::Tick loss_tick = now;
            if (sk != nullptr) {
                if (sk->state == seeker_state::kMemory) {
                    const std::uint64_t memory_ticks = ticks_for(def.seeker.memory_time);
                    const std::uint64_t since = static_cast<std::uint64_t>(sk->state_since_tick);
                    if (now >= since + memory_ticks) {
                        ballistic = true;
                        loss_tick = since + memory_ticks;
                    }
                } else if (sk->state == seeker_state::kOff && !has_aim) {
                    ballistic = true;
                    loss_tick = sk->state_since_tick;
                }
            }

            if (ballistic) {
                g.phase = guidance_phase::kBallistic;
                g.accel_command = {};
                // After self_destruct_after_loss seconds from the loss the
                // flight ends LostTarget, on the same floored-tick convention
                // as the memory timer above. A zero limit ends it the same
                // tick the flight turns ballistic — "self-destruct as soon
                // as it goes ballistic" (data/weapons/README.md); with the
                // Search-spawn grace that is not the spawn tick.
                const std::uint64_t limit_ticks = ticks_for(def.limits.self_destruct_after_loss);
                if (now >= loss_tick + limit_ticks) {
                    end_flight(b, sig, end_reason::kLostTarget, now);
                    // The W05 end_flight contract: a caller that ends a
                    // flight itself zeroes the kinematics acceleration until
                    // that is settled, and emits Destroyed beside the call.
                    kin.acceleration = {};
                    emit(events_, world, ecs.sim_id(e), b.type, sim::EventKind::Destroyed, b.s.ecef,
                         b.s.velocity, sig.size);
                }
                return;
            }

            // Track or held memory: the law runs on the held values. A
            // Memory track inside its memory_time keeps the last los and
            // los_rate, which is what memory means for the seeker.
            // TODO (P2, review minor): the phase field does not yet mean
            // what the plan's names say — a tracking round inside the
            // unlock_time reports Terminal, kUnlock really means "no track
            // yet", and kBallistic is left stale when the seeker goes
            // Off -> Search. No effect on the dynamics, but W08's debug
            // readout and P2's Midcourse read it; settle it when Midcourse
            // lands.
            const bool tracking = sk != nullptr && (sk->state == seeker_state::kTrack ||
                                                    sk->state == seeker_state::kMemory);
            if (tracking && sk->state == seeker_state::kTrack) {
                g.phase = guidance_phase::kTerminal;
            }
            // P1 runs the law for ProNav in Terminal only; the Midcourse,
            // FixedPoint and LaserHome laws are P2 (zero command until then).
            if (g.phase != guidance_phase::kTerminal || def.guidance.kind != GuidanceKind::ProNav ||
                !tracking) {
                g.accel_command = {};
                return;
            }

            // Unlock: zero command for unlock_time after launch (the munition
            // flies straight off the rail or falls clear).
            if (b.s.age < def.guidance.unlock_time) {
                g.accel_command = {};
                return;
            }
            // The command is written UNSCALED (owner decision, W09): the
            // post-unlock g-limit ramp scales the airframe's lift limit in
            // step_body (StepInput::g_ramp, fed by MunitionSystem::step from
            // g_ramp_factor), not the command — gravity compensation and the
            // rest of the law stay full through the ramp.
            g.accel_command = pronav_accel(def.guidance, *sk, b.s.velocity, env_.down(b.s.ecef));

            // Debug counters (W08). g_available is the ramped lift limit of
            // the last dynamics step (zero before the first one, hence the
            // age test); the clamp itself stays in step_body. Two known
            // coarsenesses, fine for a debug counter but not a guard: the
            // limit is one tick old, and the comparison is against the raw
            // command while step_body drops its along-velocity component
            // first, so a large lead angle over-counts.
            const double cmd_g = sim::norm(g.accel_command) / fm::kG0;
            if (cmd_g > g.max_commanded_g) {
                g.max_commanded_g = cmd_g;
            }
            if (b.s.age > 0.0 && cmd_g > b.s.g_available) {
                ++g.saturated_ticks;
            }
        });
}

}  // namespace viper::weapons
