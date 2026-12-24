// The munition entity: spawn and the weapons.dynamics Physics system. The
// integration itself is step_body (body.cpp); this file feeds it the
// environment, ends the flight and publishes the result to Kinematics.
#include "weapons_internal.hpp"

#include <viper/core/log.hpp>
#include <viper/core/profile.hpp>
#include <viper/sim/tick.hpp>
#include <viper/weapons/fuze.hpp>
#include <viper/weapons/guidance.hpp>
#include <viper/weapons/munition.hpp>
#include <viper/world/components.hpp>

#include <algorithm>
#include <cmath>

namespace viper::weapons {

namespace {

// Rotation with these body axes (ECEF unit vectors) as a quaternion. The
// drone, the bandit and the radar tests each carry the same private copy.
sim::Quat from_axes(const sim::Vec3& x, const sim::Vec3& y, const sim::Vec3& z) noexcept {
    const double m00 = x.x, m10 = x.y, m20 = x.z;
    const double m01 = y.x, m11 = y.y, m21 = y.z;
    const double m02 = z.x, m12 = z.y, m22 = z.z;
    const double tr = m00 + m11 + m22;
    sim::Quat q;
    if (tr > 0.0) {
        const double s = std::sqrt(tr + 1.0) * 2.0;
        q = {0.25 * s, (m21 - m12) / s, (m02 - m20) / s, (m10 - m01) / s};
    } else if (m00 > m11 && m00 > m22) {
        const double s = std::sqrt(1.0 + m00 - m11 - m22) * 2.0;
        q = {(m21 - m12) / s, 0.25 * s, (m01 + m10) / s, (m02 + m20) / s};
    } else if (m11 > m22) {
        const double s = std::sqrt(1.0 + m11 - m00 - m22) * 2.0;
        q = {(m02 - m20) / s, (m01 + m10) / s, 0.25 * s, (m12 + m21) / s};
    } else {
        const double s = std::sqrt(1.0 + m22 - m00 - m11) * 2.0;
        q = {(m10 - m01) / s, (m02 + m20) / s, (m12 + m21) / s, 0.25 * s};
    }
    return sim::normalized(q);
}

// `v` with its component along the unit vector `x` removed, and its norm.
struct Square {
    sim::Vec3 v;
    double norm;
};
Square square_to(const sim::Vec3& v, const sim::Vec3& x) noexcept {
    const sim::Vec3 r = v - x * sim::dot(v, x);
    return {r, sim::norm(r)};
}

// Below this the reference is within about 1 mrad of the axis: it no longer
// fixes the roll.
constexpr double kMinReference = 1e-3;
// Below this the body axis is "no axis" (it is unit length when it exists).
constexpr double kMinAxis = 0.5;
// Below this range there is no direction, so no closing rate (W08 P4 debug
// counters): the same floor the scenario runner's segment walk uses for its
// closing rates. Far below any physical value; it only bites on a degenerate
// (co-located) state, where the closing rate is meaningless anyway.
constexpr double kMinDebugRange = 1e-9;
// Below this the inherited rail-seeker axis is "no axis" (W10b P4): the same
// floor the in-flight seeker uses for a unit vector's norm (seeker.cpp's
// kMinLos). A degenerate inherited axis falls back to the boresight, as the
// Search entry does.
constexpr double kMinSeekerAxis = 1e-9;

// W08 P4: the per-tick telemetry counters (MunitionDebug, munition.hpp) —
// the plan's "small debug component": saturated-g ticks, minimum closing
// speed, lock-loss cause. Telemetry only: the update reads state (the
// guidance command, the available g, the seeker, the target's kinematics)
// and writes the component; nothing here feeds step_body or changes a force,
// an acceleration, a guidance decision or a trajectory — the simulation is
// bit-identical with or without the component. Called from step() before
// step_body, for every live munition that carries the component (munitions
// of an older save do not carry it; the caller skips them).
void update_debug_counters(sim::Ecs& ecs, sim::Entity e, MunitionBody& b, const StepInput& in,
                           const MunitionGuidance* guide) noexcept {
    MunitionDebug& d = ecs.get<MunitionDebug>(e);

    // Saturated-g ticks: the commanded g (|accel_command| / kG0, the unit
    // g_available is already in) strictly above the available g. The same
    // rule as MunitionGuidance::saturated_ticks (guidance.cpp), read at the
    // same place in the tick — before step_body, so the limit is the previous
    // step's ramped lift limit, zero before the first one (hence the age
    // gate) — from the same inputs, so for a munition with guidance the two
    // counters agree tick for tick. The guidance system writes no command on
    // the ticks its law does not run (accel_command zero), and a zero command
    // never exceeds the non-negative limit, so those ticks count on neither.
    if (guide != nullptr && b.s.age > 0.0) {
        const double cmd_g = sim::norm(in.accel_command) / fm::kG0;
        if (cmd_g > b.s.g_available) {
            ++d.saturated_g_ticks;
        }
    }

    // The lock-loss cause and the closing rate need the seeker: it records
    // why it lost the track (loss_cause, W10), and it names the target the
    // closing rate is measured against. No seeker (an unguided round): no
    // loss cause, no closing data — the counters stay at their defaults and
    // the runner reads the absence honestly.
    if (!ecs.has<MunitionSeeker>(e)) {
        return;
    }
    const MunitionSeeker& sk = ecs.get<MunitionSeeker>(e);
    // Mirror the seeker's recorded cause every tick: kNone while it holds a
    // track, the cause of the loss once it has one (W10's Off is terminal, so
    // it stays to the end; a future re-acquisition clears it there, as the
    // seeker does). The seeker stays the source of truth; this is the uniform
    // copy the scenario runner reads.
    d.lock_loss_cause = sk.loss_cause;
    // The closing rate is measured against the current target, or the
    // intended one once the track is gone (the round was still launched at
    // it): the minimum over the flight is recorded, per the plan, as a future
    // energy cross-check; no miss reason reads it yet.
    const sim::SimId tid = sk.target.valid() ? sk.target : sk.intended;
    if (!tid.valid()) {
        return;  // launched at nothing: no target to close on
    }
    const sim::Entity t = ecs.find(tid);
    if (t.is_null() || !ecs.has<world::Kinematics>(t)) {
        return;  // the target is gone: no closing rate to record
    }
    const world::Kinematics& tk = ecs.get<world::Kinematics>(t);
    const sim::Vec3 rel = tk.ecef - b.s.ecef;
    const double range = sim::norm(rel);
    if (range <= kMinDebugRange) {
        return;  // co-located: no direction, no closing rate
    }
    const double closing = -sim::dot(rel * (1.0 / range), tk.velocity - b.s.velocity);
    if (d.closing_seen == 0 || closing < d.min_closing_speed) {
        d.min_closing_speed = closing;
        d.closing_seen = 1;
    }
}

}  // namespace

sim::Quat munition_attitude(const PointMass& s, const sim::Vec3& down,
                            const sim::Quat& previous) noexcept {
    const sim::Vec3 axis = body_axis(s);
    const double n = sim::norm(axis);
    if (n < kMinAxis) {
        return previous;
    }
    const sim::Vec3 x = axis / n;
    Square z = square_to(down, x);
    if (z.norm < kMinReference) {
        z = square_to(sim::rotate(previous, {0.0, 0.0, 1.0}), x);
    }
    if (z.norm < kMinReference) {
        // The old belly lay along the new axis too: build it from the old
        // right wing instead, which is square to the old axis.
        const Square y = square_to(sim::rotate(previous, {0.0, 1.0, 0.0}), x);
        if (y.norm < kMinReference) {
            return previous;
        }
        const sim::Vec3 yn = y.v / y.norm;
        return from_axes(x, yn, sim::cross(x, yn));
    }
    const sim::Vec3 zn = z.v / z.norm;
    return from_axes(x, sim::cross(zn, x), zn);
}

void end_flight(MunitionBody& b, world::Signature& sig, std::uint8_t reason,
                sim::Tick now) noexcept {
    b.phase = phase::kDead;
    b.end_reason = reason;
    b.dead_tick = now;
    // A dead round is a wreck: no motor heat, no radar return.
    sig.heat = 0.0;
    sig.rcs = {};
}

sim::Entity spawn_munition(sim::World& world, const WeaponLibrary& library, std::uint16_t type,
                           const LaunchState& launch, sim::EventBuffer* events) {
    const WeaponDefinition& def = library[type];  // throws for an unknown type

    // The launch-kind eject kick, shared with fly_out via
    // weapons_internal.hpp (review S3): the predictor must start from the
    // state the live spawn produces, so the reproduction tests compare the
    // same flight — one definition, not a pair of copies kept in sync.
    const sim::Vec3 velocity = launch_velocity(def, launch);

    // A diagnostic, not a guard: it reads the inertial velocity, so a round
    // at rest in strong wind is not warned about, though its flight is still
    // wrong (the thrust follows the air velocity).
    if (def.motor.burn_time > 0.0 && sim::norm(velocity) < 1.0) {
        VIPER_LOG_WARN("weapons",
                       "munition type {} starts in Boost at {} m/s: thrust follows the air "
                       "velocity, so it will not fly along the launch attitude (W15)",
                       type, sim::norm(velocity));
    }

    sim::Ecs& ecs = world.ecs();
    // The guidance and seeker components ride along when they have a reason
    // to exist (W09): a definition that guides gets MunitionGuidance, and a
    // definition that guides or carries a seeker of its own gets
    // MunitionSeeker — keyed on the definition, not on the launch, so a
    // radar weapon launched with no designation still has a seeker a real
    // seeker system can write to (W13). MunitionDebug (W08 P4) rides along
    // for every munition: the telemetry counters exist for guided and
    // unguided rounds alike (an unguided round's stay at their defaults).
    // One create, outside any ECS iteration.
    sim::ComponentMask mask = sim::mask_of<MunitionBody, MunitionDebug, MunitionFuze,
                                           world::Kinematics, world::Signature>();
    if (def.guidance.kind != GuidanceKind::None) {
        mask |= sim::component_bit<MunitionGuidance>();
    }
    if (def.guidance.kind != GuidanceKind::None || def.seeker.kind != SeekerKind::None) {
        mask |= sim::component_bit<MunitionSeeker>();
    }
    const sim::Entity e = ecs.create(mask);

    MunitionBody& b = ecs.get<MunitionBody>(e);
    b.type = type;
    b.phase = def.motor.burn_time > 0.0 ? phase::kBoost : phase::kCoast;
    b.s.ecef = launch.ecef;
    b.s.velocity = velocity;
    b.s.mass = def.airframe.mass_launch;
    b.launcher = launch.launcher;
    b.side = launch.side;
    b.rng = world.make_stream(ecs.sim_id(e).value, world::rng::kPurposeMunition);
    // The fuze measures arm_distance from the release point (W11).
    // (Components start zeroed, not at their member initialisers.)
    MunitionFuze& fuze = ecs.get<MunitionFuze>(e);
    fuze.launch_point = launch.ecef;
    fuze.min_miss = kNoMiss;

    // The midcourse drift direction is drawn HERE, at spawn (owner decision,
    // W09 P3): track noise now shares this stream (drawn at every seeker
    // update), so drawing the one-shot direction at spawn fixes the stream
    // order — draw #1 is always the drift direction, noise follows — instead
    // of letting it sit wherever the first midcourse tick happens to fall.
    // Only the midcourse kind uses the direction (the all-zero field is the
    // "not drawn" sentinel for every other kind); the draw is from the saved
    // stream, so it is deterministic and snapshot-safe. W09 P2 drew it at
    // midcourse entry instead; the draw is the same, only its place in the
    // stream moved.
    if (def.guidance.kind == GuidanceKind::MidcourseThenProNav ||
        (def.guidance.kind == GuidanceKind::FixedPoint &&
         def.seeker.kind == SeekerKind::AntiRadiation)) {
        ecs.get<MunitionGuidance>(e).drift_direction = draw_unit_direction(b.rng);
    }
    // A FixedPoint round's aim point is fixed at release (W14 DRIFT): seed
    // it from the launch, stamped with the spawn tick as its support tick
    // (support_interval=0, so no support system ever rewrites it).
    if (def.guidance.kind == GuidanceKind::FixedPoint && launch.has_aim_point &&
        ecs.has<MunitionGuidance>(e)) {
        MunitionGuidance& g = ecs.get<MunitionGuidance>(e);
        g.aim_point = launch.aim_point;
        g.last_support_tick = static_cast<std::uint32_t>(world.tick());
    }

    if (ecs.has<MunitionSeeker>(e)) {
        // The seeker starts in Search, not Off (owner decision, W09): until
        // W10 nothing writes it, so a round whose seeker never acquires must
        // not take the Off-with-no-aim-point ballistic entry and vanish at
        // burnout — it flies on as it did before W09. A real seeker that gives
        // up goes Off, and then the ballistic entry is correct: it had its
        // chance and lost. The launch target, when there is one, is recorded
        // as what the round was launched at, for the seeker and the reports;
        // a seeker writer sets `target` when it acquires. The timer contract
        // (guidance.hpp): every state change sets state_since_tick, so the
        // spawn sets it for the entry below.
        //
        // W10b P4: when the launch carried the rail seeker's Track (the
        // launcher's pre-launch seeker was locked at release), the round
        // leaves the rail already locked — on the same target, the slaved
        // axis, the signal and the threshold (the plan: "the munition
        // inherits the seeker state at launch"). The in-flight seeker takes
        // the track over at its next update (100 Hz): los_rate, range,
        // closing and the filter are its to write; until then the track
        // holds, as between any two seeker updates (zero-order hold). los
        // follows the axis, as every seeker writer does. range 0 and closing
        // -1 are the passive seeker's unknowns — a spawned component is
        // zero-filled, so closing is set here, not left to the member
        // initialiser (0 would read as "known, closing at 0 m/s"). A
        // hand-built launch with seeker_locked but no valid target launches
        // in Search: the Track is on a target, and there is none to name.
        MunitionSeeker& sk = ecs.get<MunitionSeeker>(e);
        if (launch.seeker_locked && launch.target.valid()) {
            sk.state = seeker_state::kTrack;
            sk.target = launch.target;
            sk.intended = launch.target;
            const double an = sim::norm(launch.seeker_axis);
            sk.axis = an > kMinSeekerAxis ? launch.seeker_axis * (1.0 / an)
                                          : sim::rotate(launch.attitude, {1.0, 0.0, 0.0});
            sk.los = sk.axis;
            sk.signal = launch.seeker_signal;
            sk.threshold = launch.seeker_threshold;
            sk.range = 0.0;
            sk.closing = -1.0;
        } else {
            sk.state = seeker_state::kSearch;
            if (launch.target.valid()) {
                sk.intended = launch.target;
            }
            // Boresight at launch (W10): the head starts along the jet's nose —
            // the launch attitude's body x — so the field of view opens where the
            // round will fly. Spawn is the place (worker decision, W10 P1 — no
            // owner decision pending): the
            // component is well defined from the spawn tick (a snapshot or a test
            // reads a unit axis before the first seeker update, up to four ticks
            // later), and the launch state belongs with the rest of the launch
            // state. The W09 design review noted spawn left `axis` at zero; the
            // basic IR seeker (weapons.seekers) reads it now, and falls back to
            // the body axis when it is zero.
            sk.axis = sim::rotate(launch.attitude, {1.0, 0.0, 0.0});
        }
        sk.state_since_tick = static_cast<std::uint32_t>(world.tick());
    }

    world::Kinematics& kin = ecs.get<world::Kinematics>(e);
    kin.ecef = launch.ecef;
    kin.velocity = velocity;
    kin.attitude = launch.attitude;

    world::Signature& sig = ecs.get<world::Signature>(e);
    // skin_heat and hardness stay 0 (as the drone's, drone.cpp:240).
    sig.heat = b.phase == phase::kBoost ? kBurningHeat : 0.0;
    sig.heat_aspect = {1.0, 1.0, 1.0};
    sig.rcs = {kRcs, kRcs, kRcs};
    sig.size = kSize;
    sig.category = world::category::kMunition;
    sig.side = launch.side;
    emit(events, world, ecs.sim_id(e), type, sim::EventKind::Launch, launch.ecef, velocity,
         sig.size);
    return e;
}

void collect_munitions(const sim::World& world, std::vector<sim::EntityPose>& out) {
    const std::size_t first = out.size();
    world.ecs().each_chunk<MunitionBody, world::Kinematics>(
        [&](std::uint32_t n, const sim::Entity* es, const MunitionBody* bodies,
            const world::Kinematics* kin) {
            for (std::uint32_t i = 0; i < n; ++i) {
                sim::EntityPose p;
                p.id = world.ecs().sim_id(es[i]).value;
                p.kind = munition_kind(bodies[i].type);
                p.ecef = kin[i].ecef;
                p.velocity = kin[i].velocity;
                p.attitude = kin[i].attitude;
                p.visual.burning = bodies[i].phase == phase::kBoost ? 1.0 : 0.0;
                p.visual.speed = bodies[i].phase == phase::kDead ? 0.0 : bodies[i].s.speed;
                out.push_back(p);
            }
        });
    // Chunk order is storage order; ids are what the renderer keys on.
    std::sort(out.begin() + static_cast<std::ptrdiff_t>(first), out.end(),
              [](const sim::EntityPose& a, const sim::EntityPose& b) { return a.id < b.id; });
}

MunitionSystem::MunitionSystem(sim::World& world, const world::Environment& env,
                               const WeaponLibrary& library)
    : env_(env), library_(library) {
    register_components(world.ecs());
    world.add_system(sim::RateGroup::Physics, "weapons.dynamics", [this](sim::World& w) {
        VIPER_PROFILE_ZONE("weapons.dynamics");
        step(w);
    });
}

void MunitionSystem::step(sim::World& world) {
    const double dt = sim::kTickSeconds;
    const sim::Tick now = world.tick();
    sim::Ecs& ecs = world.ecs();
    expired_.clear();

    ecs.each<MunitionBody, world::Kinematics, world::Signature>(
        [&](sim::Entity e, MunitionBody& b, world::Kinematics& kin, world::Signature& sig) {
            if (b.phase == phase::kDead) {
                // Kept for one full second so presentation and the scenario
                // runner see the end state; destroyed after the loop. No
                // event: Destroyed went out at the death tick.
                if (now >= b.dead_tick + sim::kBaseRateHz) {
                    expired_.push_back(e);
                }
                return;
            }
            if (b.phase == phase::kAttached) {
                return;  // on the launcher: no one moves it yet
            }

            // Throws for a type the library lacks (see the class comment).
            const WeaponDefinition& def = library_[b.type];
            PointMass& s = b.s;
            StepInput in;
            in.def = &def;
            in.air = env_.air(s.ecef);
            in.wind = env_.wind_ecef(s.ecef);
            in.down = env_.down(s.ecef);
            // The command the guidance system (weapons.guidance, registered
            // ahead of this one) wrote this tick; zero without one.
            const MunitionGuidance* guide =
                ecs.has<MunitionGuidance>(e) ? &ecs.get<MunitionGuidance>(e) : nullptr;
            in.accel_command = guide != nullptr ? guide->accel_command : sim::Vec3{};
            // The g-limit ramp (owner decision, W09): the guidance authority
            // ramps in after the unlock, scaling the lift limit
            // (StepInput::g_ramp), never the command. A pure function of the
            // age and the definition's unlock/ramp timing; 1.0 without a
            // guidance component, so unguided rounds are unaffected.
            if (guide != nullptr) {
                in.g_ramp =
                    g_ramp_factor(s.age, def.guidance.unlock_time, def.guidance.g_ramp_time);
            }

            // W08 P4: the per-tick telemetry counters (MunitionDebug), before
            // the step: the counters see the state the step starts from — the
            // command guidance wrote this tick and the limit of the last step
            // — the same state the guidance system's own saturated counter
            // reads. Telemetry only; the step below is unchanged.
            if (ecs.has<MunitionDebug>(e)) {
                update_debug_counters(ecs, e, b, in, guide);
            }

            const sim::Vec3 velocity_before = s.velocity;
            // "After burnout" for the speed check is the state on entry:
            // s.speed is the start-of-step airspeed (body.hpp), so a step
            // that began under thrust must not end the flight as slow.
            const bool coasting_on_entry = b.phase == phase::kCoast;
            step_body(s, in, dt);

            if (b.phase == phase::kBoost && s.age >= def.motor.burn_time) {
                b.phase = phase::kCoast;
                emit(events_, world, world.ecs().sim_id(e), b.type, sim::EventKind::Burnout, s.ecef,
                     s.velocity, sig.size);
            }

            // The plan's order: the ground, the flight-time limit, then too
            // slow after burnout. A ground death leaves the position below the
            // surface (up to a step's travel), so it is no blast point.
            //
            // W11: an ARMED round is not ended here when a fuze system runs
            // behind this one (defer_ground_to_fuze): the ground is one of the
            // fuze's impact triggers, and weapons.fuze, later in this same
            // tick, interpolates back to the crossing, bursts it there (kFuzed,
            // GroundImpact, Burst, Destroyed) and so owns the end state and the
            // events. Arming is judged on the post-step state by the same
            // function (fuze_arms) the fuze uses, so the two agree within the
            // tick. An unarmed round is a dud and ends here as it always did,
            // below the surface, with no damage.
            std::uint8_t reason = end_reason::kNone;
            const bool below = env_.height_above_ground(s.ecef) < 0.0;
            bool fuze_owns_ground = false;
            if (below && ground_to_fuze_ && ecs.has<MunitionFuze>(e)) {
                const MunitionFuze& fz = ecs.get<MunitionFuze>(e);
                fuze_owns_ground = fz.armed != 0 ||
                                   fuze_arms(def.fuze, s.age, sim::norm(s.ecef - fz.launch_point));
            }
            if (below && !fuze_owns_ground) {
                reason = end_reason::kGround;
            } else if (s.age > def.limits.max_flight_time) {
                // Also for a round deferred to the fuze: if weapons.fuze ever
                // failed to step it, the timeout still ends it (a deferred
                // round below the surface must not be immortal).
                reason = end_reason::kTimeout;
            } else if (!below && coasting_on_entry && s.speed < def.limits.min_speed) {
                reason = end_reason::kSlow;
            }
            if (reason != end_reason::kNone) {
                end_flight(b, sig, reason, now);
                // GroundImpact only for the ground (position caveat: see
                // EventKind::GroundImpact); Destroyed for every reason, now,
                // since the round stops being live here.
                if (reason == end_reason::kGround) {
                    emit(events_, world, world.ecs().sim_id(e), b.type,
                         sim::EventKind::GroundImpact, s.ecef, s.velocity, sig.size);
                }
                emit(events_, world, world.ecs().sim_id(e), b.type, sim::EventKind::Destroyed,
                     s.ecef, s.velocity, sig.size);
            }

            kin.ecef = s.ecef;
            kin.velocity = s.velocity;
            kin.acceleration =
                b.phase == phase::kDead ? sim::Vec3{} : (s.velocity - velocity_before) / dt;
            kin.attitude = munition_attitude(s, in.down, kin.attitude);

            sig.heat = b.phase == phase::kBoost ? kBurningHeat : 0.0;
        });

    // Destroying inside each() is not allowed: handles were collected above.
    for (const sim::Entity e : expired_) {
        world.ecs().destroy(e);
    }
}

}  // namespace viper::weapons
