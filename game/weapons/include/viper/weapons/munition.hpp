// The munition entity and its dynamics system (docs/plans/W05-munition-dynamics.md).
//
// A munition is an entity with MunitionBody (the point mass of body.hpp plus
// its life-cycle), Kinematics and Signature. The Physics system
// "weapons.dynamics" steps every body that is flying with step_body, ends it
// on the ground, at its flight-time limit or when it has slowed down, and
// destroys it one second after it died, so presentation and the scenario
// runner can see the end state.
//
// Guidance (W09): the weapons.guidance system writes the lateral acceleration
// command into MunitionGuidance, and the dynamics system below reads it for
// every munition that has one (zero otherwise), so a body without guidance
// flies a ballistic or boosted straight path.
// The fuze (W11, fuze.hpp) is a separate system that runs after this one.
//
// Presentation (W05 P3a): the system and spawn_munition leave one-shot events
// (Launch, Burnout, GroundImpact, Destroyed: the last at the tick the flight
// ends, for every end reason, not at the removal) in a sim::EventBuffer they are
// given, and collect_munitions lists the poses with their VisualState. Both
// only read sim state; the buffer is not part of it.
#pragma once

#include <viper/core/pcg.hpp>
#include <viper/sim/ecs.hpp>
#include <viper/sim/ids.hpp>
#include <viper/sim/presentation.hpp>
#include <viper/sim/vec.hpp>
#include <viper/sim/world.hpp>
#include <viper/weapons/body.hpp>
#include <viper/weapons/library.hpp>
#include <viper/world/environment.hpp>
#include <viper/world/ids.hpp>

#include <array>
#include <cstdint>
#include <string_view>
#include <vector>

namespace viper::weapons {

// MunitionBody::phase.
namespace phase {
inline constexpr std::uint8_t kAttached = 0;  // still on the launcher (no one spawns these yet)
inline constexpr std::uint8_t kBoost = 1;     // flying, motor burning
inline constexpr std::uint8_t kCoast = 2;     // flying, motor out (or never had one)
inline constexpr std::uint8_t kDead = 3;      // ended; removed one second later
}  // namespace phase

// MunitionBody::end_reason.
namespace end_reason {
inline constexpr std::uint8_t kNone = 0;
inline constexpr std::uint8_t kGround = 1;      // W05: height above ground below zero
inline constexpr std::uint8_t kTimeout = 2;     // W05: age past max_flight_time
inline constexpr std::uint8_t kSlow = 3;        // W05: below min_speed after burnout
inline constexpr std::uint8_t kFuzed = 4;       // W11: the fuze burst it (detonation)
inline constexpr std::uint8_t kLostTarget = 5;  // W09/W12 set it (self-destruct after loss)
// W11: it struck an entity before it was armed (a dud: no burst, no damage).
// A dud on the ground is kGround (the dynamics system ends it), so a dud
// reads as an end by its reason without the fuze having gone off.
inline constexpr std::uint8_t kDud = 6;
// W07: the fly-out predictor (fly_out) ran out of steps before any of the
// dynamics ends — the predicted flight was cut short, not completed. The
// live stack has no step bound and never sets this; it exists so a
// FlyoutResult's end reason is complete (review S5) and so a cue or a
// bisection can tell a cut-short flight from a natural end.
inline constexpr std::uint8_t kSteps = 7;
}  // namespace end_reason

// The entity's flight state, Saved (world::component 32).
struct MunitionBody {
    static constexpr sim::ComponentId kComponentId = world::component::kMunitionBody;
    static constexpr std::string_view kComponentName = "weapons.MunitionBody";
    static constexpr sim::Persistence kPersistence = sim::Persistence::Saved;
    static constexpr std::uint32_t kVersion = 1;

    std::uint16_t type = 0;  // WeaponLibrary index
    std::uint8_t phase = phase::kAttached;
    std::uint8_t end_reason = end_reason::kNone;
    PointMass s;
    sim::SimId launcher;
    std::uint8_t side = 0;
    core::Pcg32 rng;
    // Not in the plan's struct: the tick at which the body went Dead. The
    // system destroys a dead body one full second (kBaseRateHz ticks) later;
    // a map held by the system would be sim state outside the component and
    // would not survive a snapshot. Meaningful only while phase == kDead; set
    // it through end_flight, never by hand.
    std::uint64_t dead_tick = 0;

    // PointMass is flattened here: nested structs are not a supported field
    // type (sim/fields.hpp), and the point mass has no other saved home.
    template <typename S, typename V>
    static void fields(S& s, V&& v) {
        v("type", s.type);
        v("phase", s.phase);
        v("end_reason", s.end_reason);
        v("ecef", s.s.ecef);
        v("velocity", s.s.velocity);
        v("mass", s.s.mass);
        v("age", s.s.age);
        v("accel_achieved", s.s.accel_achieved);
        v("alpha", s.s.alpha);
        v("speed", s.s.speed);
        v("mach", s.s.mach);
        v("qbar", s.s.qbar);
        v("g_available", s.s.g_available);
        v("launcher", s.launcher);
        v("side", s.side);
        v("rng", s.rng);
        v("dead_tick", s.dead_tick);
    }
};
// 3 Vec3 (ecef, velocity, accel_achieved) and 7 scalars: a member added to
// PointMass must also go into fields() above (no hash test can see the miss).
static_assert(sizeof(PointMass) == 16 * sizeof(double),
              "PointMass changed: update MunitionBody::fields()");

// The munition's per-tick telemetry counters (W08 P4, world::component 38,
// Saved): the plan's "small debug component" — "The reason is derived from
// logged state, not guessed: the munition records per-tick counters in a
// small debug component (saturated-g ticks, lock-loss cause, minimum closing
// speed). These counters are sim state and saved."
//
// The weapons.dynamics system (munition_system.cpp) updates the counters of
// every live munition that carries the component, once per Physics tick.
// Telemetry only: the update reads state (the guidance command, the available
// g, the seeker, the target's kinematics) and never changes a force, an
// acceleration, a guidance decision or a trajectory — the simulation is
// bit-identical with or without the component. spawn_munition gives every
// munition it creates the component; munitions of an older save (saved before
// the component existed) do not have it, the system skips them, and the
// scenario runner reads the absence as "no debug data" — exactly as it reads
// a missing reason today.
//
// APPEND-ONLY: the component is new (id 38, free until W08 P4); a field may
// be added at the end with fields() updated, never reordered or removed —
// snapshots carry the fields in this order.
struct MunitionDebug {
    static constexpr sim::ComponentId kComponentId = world::component::kMunitionDebug;
    static constexpr std::string_view kComponentName = "weapons.MunitionDebug";
    static constexpr sim::Persistence kPersistence = sim::Persistence::Saved;
    static constexpr std::uint32_t kVersion = 1;

    // Ticks where the command asked for more g than the airframe had: the
    // commanded g (|MunitionGuidance::accel_command| / fm::kG0, the same unit
    // as g_available) strictly above PointMass::g_available. The same rule as
    // MunitionGuidance::saturated_ticks (guidance.cpp), read at the same place
    // in the tick — before this tick's step_body, so the limit is the previous
    // step's ramped lift limit, zero before the first one (hence the munition
    // system's age gate) — from the same inputs, so for a munition with
    // guidance the two counters agree tick for tick. This is the uniform copy
    // the scenario runner reads: it exists for every munition, guided or not
    // (an unguided round commands no g, so the count stays zero).
    std::uint32_t saturated_g_ticks = 0;

    // The smallest closing rate seen so far, m/s: the minimum over the ticks
    // where the munition's seeker named a target — its current target, or the
    // intended one once the track is gone — whose entity exists and whose
    // range is above the degenerate floor, of
    // -dot(unit(target - munition), target_velocity - munition_velocity).
    // Valid only while closing_seen is set; a munition with no seeker (or one
    // that never named a target) carries no closing data, honestly flagged.
    // The runner's per-tick segment walk remains the full answer for the
    // energy reason; this counter is recorded per the plan as a future
    // per-munition cross-check - no reason reads it yet.
    std::uint8_t closing_seen = 0;  // 0: no closing rate seen yet
    double min_closing_speed = 0.0;

    // The lock-loss cause mirrored from MunitionSeeker::loss_cause
    // (loss_cause::*, guidance.hpp; 0 is kNone — no loss recorded). The
    // dynamics system copies the seeker's recorded cause every tick, so the
    // cause rides along uniformly for munitions with a seeker; the seeker
    // stays the source of truth (it is the one that records why it lost the
    // track). kNone while the seeker holds a track; a loss cause stays until
    // the munition ends (W10's Off is terminal). The scenario runner refines
    // a lost-target end with it — kFov reads as fov, kMasked as masked;
    // kSignal refines nothing (it does not say which weakness lost the lock,
    // and naming one would be a guess).
    std::uint8_t lock_loss_cause = 0;

    template <typename S, typename V>
    static void fields(S& s, V&& v) {
        v("saturated_g_ticks", s.saturated_g_ticks);
        v("closing_seen", s.closing_seen);
        v("min_closing_speed", s.min_closing_speed);
        v("lock_loss_cause", s.lock_loss_cause);
    }
};

// The only way to end a munition's flight. Sets phase Dead, `end_reason`
// (end_reason::k*), dead_tick = `now` and turns the signature into a wreck's
// (no heat, no radar return). W09/W11/W12 set kFuzed and kLostTarget through
// it: writing phase = kDead directly leaves dead_tick at 0, so the dynamics
// system destroys the body on its next step, and the body keeps its heat and
// RCS. When the dynamics system ends a flight, the body's kinematics keep
// the impact position and velocity (effects and the scenario runner read
// them) and get zero acceleration. end_flight does not take the kinematics,
// so a caller that ends a flight itself (W09/W11) must zero the acceleration
// until that is settled. end_flight emits no events: the dynamics system
// emits Destroyed for the end conditions it checks, and a caller that ends a
// flight itself emits Destroyed beside the call (published_tick convention).
void end_flight(MunitionBody& b, world::Signature& sig, std::uint8_t reason,
                sim::Tick now) noexcept;

// Placeholder signature numbers (W18 tunes them; there is no data file yet,
// so the weapon fingerprint does not change). Heat is on the scale of the
// drone's engine heat (idle 6, military 25, afterburner 80); a rocket motor
// is brighter than a jet at military power. The cross-section is small and
// the same from every aspect.
inline constexpr double kBurningHeat = 40.0;
inline constexpr double kRcs = 0.02;  // m^2 per aspect
inline constexpr double kSize = 3.0;  // m

// Where and how a munition starts. `velocity` is the carrier's (or the
// muzzle's) velocity: the launch kind of the definition adds to it.
// `attitude` is body -> ECEF, body x forward and z down; it sets the launch
// direction (the eject and tube velocities) and the first Kinematics
// attitude. Since W10 it is also required for seeker rounds: spawn sets the
// seeker axis (the boresight) from it, and a default (identity) attitude
// would give an ECEF +x axis — non-zero, so the seeker's body-axis fallback
// never fires and the head silently points the wrong way (the only spawn
// site today, f16_vehicle.cpp, sets it). `target` is recorded as
// MunitionSeeker::intended at spawn when valid; the MunitionSeeker itself is
// created from the definition, not from this field (see spawn_munition
// below).
struct LaunchState {
    sim::Vec3 ecef{};
    sim::Vec3 velocity{};
    sim::Quat attitude{};
    sim::SimId launcher;
    std::uint8_t side = 0;
    sim::SimId target;
    // The rail seeker's state at release (W10b P4): when the launcher's
    // pre-launch seeker was in Track, the round's MunitionSeeker starts in
    // Track on the same target, axis, signal and threshold instead of Search
    // on boresight (the plan: "the munition inherits the seeker state at
    // launch"). seeker_axis is the rail seeker's slaved axis, ECEF unit; a
    // hand-built state that sets seeker_locked with a degenerate axis falls
    // back to the boresight. False (the default): no inheritance, the
    // Search/boresight init.
    bool seeker_locked = false;
    sim::Vec3 seeker_axis{};
    double seeker_signal = 0.0;
    double seeker_threshold = 0.0;
    // The fixed-point designation point at release (W14 DRIFT): the
    // launcher's Designation.point_ecef, copied once for a FixedPoint def
    // when a designation exists. spawn_munition seeds MunitionGuidance from
    // it; nothing rewrites it afterwards (support_interval=0 keeps the
    // launcher-support system out). False (the default): no aim point.
    sim::Vec3 aim_point{};
    bool has_aim_point = false;
};

// Creates a munition of library type `type` with MunitionBody, Kinematics and
// Signature. A definition that guides (guidance not None) or has a seeker
// kind also gets a MunitionGuidance (phase Unlock, zero command) and a
// MunitionSeeker — state Search, or Track when the launch carries the rail
// seeker's lock (W10b P4), the launch grace: a round nothing ever
// writes stays in Search and never goes ballistic, so it flies on until a
// real seeker (W10/W13) acquires or loses it; only Off (with no aim point)
// or Memory past its expiry goes ballistic and self-destructs. A valid
// `target` is recorded as `intended`. Initial velocity: `launch.velocity`, plus eject_speed along
// body down for LaunchKind::Eject, plus eject_speed along body forward for
// GroundTube, nothing added for Rail (the plan's rule). A Rail launch from a
// stationary launcher therefore starts at rest, and that is a silently wrong
// flight, not a one-tick delay: thrust acts along the air velocity, which is
// undefined at rest, so the first step only falls; after it the air velocity
// is about 2.5 cm/s straight down (or the negative wind) and the motor
// drives the round into the ground (or along the negative wind). W15 must
// give a stationary launcher a muzzle velocity along the launch attitude;
// spawn_munition logs a warning for a Boost round starting under 1 m/s.
//
// The body starts in Boost if the motor burns (burn_time > 0) and in Coast
// otherwise. Attached is reserved for a future plan that creates bodies on the
// launcher itself (W06 releases spawn in Boost or Coast); the system ignores
// Attached bodies.
//
// Call it outside ECS iteration (it creates an entity), with the weapon and
// world components registered (the MunitionSystem constructor registers
// MunitionBody; world::register_components the other two). Throws
// std::out_of_range for a type the library does not have. The random stream
// is world.make_stream(sim_id, world::rng::kPurposeMunition).
//
// `events` (null = none) receives the Launch event. A spawn happens outside
// the systems, so the system cannot see it; the caller hands the sink in,
// and the event carries the tick the round first shows in (world.tick() + 1:
// between steps the next step publishes it, inside a command the step in
// progress does: sim::published_tick). An additive parameter, so P2's callers
// are unchanged. Launch belongs at release: spawn only creates Boost or Coast
// rounds, so the spawn is the release; if a later path spawns a round
// Attached and releases it by a phase change, Launch moves to that change.
sim::Entity spawn_munition(sim::World& world, const WeaponLibrary& library, std::uint16_t type,
                           const LaunchState& launch, sim::EventBuffer* events = nullptr);

// EntityPose::kind of a munition of library type `type`.
[[nodiscard]] constexpr std::uint32_t munition_kind(std::uint16_t type) noexcept {
    return world::kind::kMunitionBase + type;
}

// Appends the poses of every munition (all phases: an Attached round is
// still on its rail, a Dead one is listed for its second, its Destroyed event already out), in
// ascending id order, with their VisualState: burning is 1 while the motor burns (phase Boost),
// speed the airspeed of the last step (0 before the first step and for a Dead round). Read-only.
// The caller sorts the whole list by id after adding the other collectors' poses (Flight::entities
// is the pattern).
void collect_munitions(const sim::World& world, std::vector<sim::EntityPose>& out);

// The attitude the system writes to Kinematics (see munition_system.cpp):
// body x along body_axis (so the turn is visible to sensors and the
// renderer), body z (belly) toward `down` as far as that is square to x.
// Roll reference: down, so a body flies belly-down and a hard turn rolls
// nothing. The roll is a drawing convention, not physics: it has a step where
// the axis passes through vertical. Inside the 1 mrad cone around vertical
// the previous belly holds; leaving the cone on the other side snaps the roll
// by up to 180 degrees in one tick. Sim code must not read body y/z of a
// munition (aspect and radar use the nose axis only). With no axis (no
// velocity) the previous attitude is kept.
[[nodiscard]] sim::Quat munition_attitude(const PointMass& s, const sim::Vec3& down,
                                          const sim::Quat& previous) noexcept;

// The dynamics system. One object per world, created in setup code at the
// point where munitions should step relative to the other Physics systems; it
// registers the weapons components (register_components) and the Physics system
// "weapons.dynamics". It holds references only (the environment and the
// library must outlive it and the world's steps) and scratch that is rebuilt
// every tick, so it has nothing to restore after a snapshot load. The step
// looks up library[body.type] and throws for a type the library lacks, so the
// app must load snapshots with weapons::load_snapshot_checked /
// ensure_weapons_data (the weapon fingerprint guard), not plain
// sim::load_snapshot; the session does (Session::load_snapshot).
class MunitionSystem {
public:
    MunitionSystem(sim::World& world, const world::Environment& env, const WeaponLibrary& library);
    MunitionSystem(const MunitionSystem&) = delete;
    MunitionSystem& operator=(const MunitionSystem&) = delete;
    MunitionSystem(MunitionSystem&&) = delete;
    MunitionSystem& operator=(MunitionSystem&&) = delete;
    ~MunitionSystem() = default;

    // Where the step leaves Burnout, GroundImpact and Destroyed events (the
    // last two at the death tick). Null, the default, means no sink. Not sim
    // state: not saved, not hashed, so a snapshot load changes nothing here,
    // but whoever owns the buffer clears it on a load. The buffer must
    // outlive the world's steps.
    void set_event_sink(sim::EventBuffer* sink) noexcept { events_ = sink; }

    // W11: from now on a round that is armed when it reaches the ground is
    // left live for weapons.fuze, which runs later in the same tick, finds the
    // crossing and bursts it; every other ground contact (an unarmed round, a
    // round without a fuze system behind it) ends here as before. The
    // FuzeSystem constructor calls it. Set once at setup, like the event sink:
    // not sim state.
    void defer_ground_to_fuze() noexcept { ground_to_fuze_ = true; }

    // One Physics tick; registered as the system, public for tests.
    void step(sim::World& world);

private:
    const world::Environment& env_;
    const WeaponLibrary& library_;
    sim::EventBuffer* events_ = nullptr;
    bool ground_to_fuze_ = false;
    std::vector<sim::Entity> expired_;  // scratch, rebuilt every step
};

}  // namespace viper::weapons
