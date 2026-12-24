// The guidance laws and the weapons.guidance Physics system
// (docs/plans/W09-guidance-laws.md).
//
// Guidance turns what the munition believes about its target into a lateral
// acceleration command: it reads the track in MunitionSeeker (written by a
// seeker, W10/W13, or by a test-side truth seeker) or an aim point, and
// writes MunitionGuidance::accel_command. It never reads the target's true
// state — that is the plan's central rule. The command is lateral, ECEF;
// the clamp to what the airframe can do, the lift/thrust split and the
// lateral re-projection stay in step_body (W05): guidance writes only the
// command and must not re-derive alpha.
//
// The system runs at the 400 Hz Physics rate on the seeker's *held* values;
// seekers update at 100 Hz (zero-order hold). This lag is deliberate.
//
// P1 holds the slice-critical core: the Unlock gate, proportional
// navigation (with the gravity-compensation and target-acceleration data
// options) and the Ballistic entry with the LostTarget self-destruct. The
// Midcourse, FixedPoint and LaserHome laws are P2; until then those kinds
// command zero. The post-unlock g-limit ramp is not here: the command is
// written unscaled, and the ramp scales the airframe's lift limit in
// step_body (StepInput::g_ramp, fed by MunitionSystem::step from
// g_ramp_factor below) — owner decision, W09.
#pragma once

#include <viper/core/pcg.hpp>
#include <viper/fm/atmosphere.hpp>
#include <viper/sim/ecs.hpp>
#include <viper/sim/ids.hpp>
#include <viper/sim/presentation.hpp>
#include <viper/sim/vec.hpp>
#include <viper/sim/world.hpp>
#include <viper/weapons/library.hpp>
#include <viper/weapons/munition.hpp>
#include <viper/weapons/params.hpp>
#include <viper/world/environment.hpp>
#include <viper/world/ids.hpp>

#include <array>
#include <cstddef>
#include <cstdint>
#include <string_view>

namespace viper::weapons {

// MunitionSeeker::state.
namespace seeker_state {
inline constexpr std::uint8_t kOff = 0;     // no track (the seeker is dark)
inline constexpr std::uint8_t kSearch = 1;  // acquiring, no valid track yet
inline constexpr std::uint8_t kTrack = 2;   // locked: los and los_rate are current
inline constexpr std::uint8_t kMemory = 3;  // lock lost, last track held
}  // namespace seeker_state

// MunitionSeeker::loss_cause. The cause a seeker sets when it loses the
// track; kNone while it holds one. The basic IR seeker (W10) sets kFov, kSignal
// or kMasked; W10b adds kSun and (since P3) records the cause on the Memory
// entry — held to the terminal Off, cleared on a re-acquired Track; W13 adds
// causes (the W10b table lists decoy among them). Guidance (W13 C1) reads it:
// a non-kNone cause on an Off is the seeker's declared terminal loss, so the
// ballistic entry fires even when an aim point is held — a supported round that
// gave up self-destructs instead of flying on midcourse on a stale fix. A
// no-cause Off with an aim point (pre-activation) keeps flying.
//
// APPEND-ONLY: the values are saved in snapshots (MunitionSeeker is Saved),
// so existing values must never be renumbered — a saved 2 has to keep
// meaning kSignal in every future snapshot. New causes go on the end.
namespace loss_cause {
inline constexpr std::uint8_t kNone = 0;
inline constexpr std::uint8_t kFov = 1;     // W10: the target left the field of view
inline constexpr std::uint8_t kSignal = 2;  // W10: the signal fell below the sensitivity
inline constexpr std::uint8_t kMasked = 3;  // W10: terrain broke the line of sight
inline constexpr std::uint8_t kSun = 4;     // W10b: the sun's pull dragged the head off the target
inline constexpr std::uint8_t kNotch = 5;   // W13: the target notched the radar seeker
inline constexpr std::uint8_t kRange =
    6;  // W13: the target was never detected / out of radar range
inline constexpr std::uint8_t kDecoy = 7;  // W12: a decoy held the head when the track was lost
inline constexpr std::uint8_t kSupportLost = 8;  // W13: the semi-active illumination stopped
}  // namespace loss_cause

// MunitionGuidance::phase.
namespace guidance_phase {
inline constexpr std::uint8_t kUnlock = 0;     // off the rail, before the law runs
inline constexpr std::uint8_t kMidcourse = 1;  // support-updated flight (P2 law)
inline constexpr std::uint8_t kTerminal = 2;   // seeker Track: the P1 law runs
inline constexpr std::uint8_t kBallistic = 3;  // zero command, self-destruct runs
}  // namespace guidance_phase

// What the previous infrared Track update saw of each decoy in view, the
// reference of the decoy gates (W12). Entries are keyed by `id`, packed from
// slot 0; an invalid id ends them. The slots exceed one aircraft's whole flare
// stock; decoys beyond them (storage order) are not gated.
struct DecoyHistory {
    static constexpr std::size_t kSlots = 32;
    std::array<sim::SimId, kSlots> id{};
    std::array<double, kSlots> signal{};  // before any discount
    std::array<sim::Vec3, kSlots> los{};  // unit
    // The rise gate has tripped. Latched: a flare rises only while it ignites.
    std::array<bool, kSlots> risen{};
};

// The track guidance reads (world::component 34, Saved). A seeker writes it
// at 100 Hz; guidance holds its values between updates (zero-order hold).
// `los` is the unit vector from the munition to the target, `los_rate` its
// rotation rate in rad/s (perpendicular to `los`); `closing` is the rate at
// which the range falls and is unknown (< 0) for a passive seeker.
//
// Timer contract (W10/W13): a seeker writer that changes `state` must also
// set `state_since_tick` to the tick of the change — guidance's ballistic
// timers read it (Off-with-no-aim-point counts from the Off entry; the
// Memory expiry counts from the Memory entry). One consequence to know:
// a Memory -> Off transition later than the memory expiry restarts the
// Off timer from the Off entry, so the self-destruct clock runs from there,
// not from the original loss (carry the first loss tick yourself if you
// want the two to coincide). spawn_munition sets `state` to Search and
// `state_since_tick` at launch (owner decision, W09): a round whose seeker
// never acquires stays in Search — and with run_time 0 (unlimited) never
// takes the ballistic entry; with run_time > 0 the Search head is spent Off
// at the run time (KESTREL: spent at 40 s, self-destruct at 45 s) and takes
// it there (W10b P3).
//
// Exit semantics (W09 design review): the self-destruct clock is
// level-triggered — it exists only while the seeker stays in a
// ballistic-triggering state (Memory past expiry, or Off with no aim point).
// A seeker that leaves Memory for anything other than Off — W13's active
// seeker returns to Search around the prediction — cancels the countdown, so
// the round resumes guidance instead of self-destructing. Which side wins is
// timing-dependent: a seeker update landing on the expiry tick beats guidance;
// one landing later lets guidance see the expired Memory for up to 4 Physics
// ticks (seekers update at 100 Hz), and a short self_destruct_after_loss can
// flip the outcome on whether memory_ticks is a multiple of the seeker rate.
// W13 must give a lost active round a terminal loss state (Off with a loss
// cause) rather than lean on this entry — see the W13 plan.
struct MunitionSeeker {
    static constexpr sim::ComponentId kComponentId = world::component::kMunitionSeeker;
    static constexpr std::string_view kComponentName = "weapons.MunitionSeeker";
    static constexpr sim::Persistence kPersistence = sim::Persistence::Saved;
    // 2 (W10b P5): the Search -> Track dwell (lock_time) appended dwell_target
    // and dwell_since_tick to the record. main carries MunitionSeeker at
    // version 1 with the shorter field list (W09 P1), so this is a schema
    // change against main, and the repo's convention for that is a bump (as
    // RadarState, Drone and PilotControls did). Without it a version-1 record
    // would not misparse — snapshot.cpp frames each chunk by size and the
    // reader is bounds-checked, so it fails as truncated — the bump buys the
    // precise "saved version 1 but this build has version 2" error instead.
    // 3 (W12 P2): the decoy-rejection history appended.
    static constexpr std::uint32_t kVersion = 3;

    std::uint8_t state = seeker_state::kOff;
    std::uint8_t loss_cause = loss_cause::kNone;
    sim::SimId target{};       // what it is tracking now (0: nothing)
    sim::SimId intended{};     // what it was launched at (for reports and the truth seeker)
    sim::Vec3 los{};           // unit, ECEF; held between seeker updates
    sim::Vec3 los_rate{};      // rad/s; held between seeker updates
    double range = 0.0;        // m
    double closing = -1.0;     // m/s; < 0 means unknown (a passive seeker)
    sim::Vec3 target_accel{};  // m/s^2, the seeker's estimate if it provides one
    double signal = 0.0;
    double threshold = 0.0;
    std::uint32_t state_since_tick = 0;  // tick `state` was entered
    sim::Vec3 axis{};                    // where the seeker head points, ECEF unit
    // The Search -> Track dwell (W10b P5, plan step 2: the strongest candidate
    // "must stay strongest for lock_time to enter Track"). dwell_target is the
    // candidate whose streak the current Search update extends (0: no dwell in
    // progress); dwell_since_tick is the tick the streak started — when
    // dwell_target first became the strongest, re-stamped when a different
    // source takes over or no candidate is lockable. Both are written only
    // while the seeker is in Search and cleared on leaving it (the Track
    // entry, or the run_time Off); they are meaningful nowhere else. The
    // snapshot carries them, so a save mid-dwell resumes the streak instead
    // of restarting it.
    sim::SimId dwell_target{};
    std::uint32_t dwell_since_tick = 0;
    // All empty outside Track. `decoy_contributor` is the previous update's
    // strongest contributor only if it was a decoy: a flare that has burnt out
    // is gone by the time the loss is attributed.
    DecoyHistory decoys{};
    std::uint32_t prev_tick = 0;  // the update `decoys` was written
    sim::SimId decoy_contributor{};

    template <typename S, typename V>
    static void fields(S& s, V&& v) {
        v("state", s.state);
        v("loss_cause", s.loss_cause);
        v("target", s.target);
        v("intended", s.intended);
        v("los", s.los);
        v("los_rate", s.los_rate);
        v("range", s.range);
        v("closing", s.closing);
        v("target_accel", s.target_accel);
        v("signal", s.signal);
        v("threshold", s.threshold);
        v("state_since_tick", s.state_since_tick);
        v("axis", s.axis);
        v("dwell_target", s.dwell_target);
        v("dwell_since_tick", s.dwell_since_tick);
        v("decoy_id", s.decoys.id);
        v("decoy_signal", s.decoys.signal);
        v("decoy_los", s.decoys.los);
        v("decoy_risen", s.decoys.risen);
        v("prev_tick", s.prev_tick);
        v("decoy_contributor", s.decoy_contributor);
    }
};

// The guidance state of one munition (world::component 33, Saved). Three
// writers, disjoint fields: the weapons.guidance system writes `phase`,
// `accel_command`, `drift` and the debug counters every Physics tick; the
// launcher support / datalink (W13) writes `aim_point`, `aim_velocity` and
// `last_support_tick` (and returns early when support_interval is 0); spawn
// writes `drift_direction` once, and for a FixedPoint round with a release
// aim point also seeds `aim_point` and `last_support_tick` (W14 DRIFT).
// The
// weapons.dynamics system reads `accel_command` and feeds it to step_body.
struct MunitionGuidance {
    static constexpr sim::ComponentId kComponentId = world::component::kMunitionGuidance;
    static constexpr std::string_view kComponentName = "weapons.MunitionGuidance";
    static constexpr sim::Persistence kPersistence = sim::Persistence::Saved;
    // 1: this branch's field list is identical to main's (nine fields, same
    // order), so a snapshot written by main reads here unchanged and the
    // layout version has not moved.
    static constexpr std::uint32_t kVersion = 1;

    std::uint8_t phase = guidance_phase::kUnlock;
    sim::Vec3 accel_command{};  // ECEF, lateral: what step_body is asked for
    // The support fields the midcourse law reads (owner ruling, Option A).
    // aim_point and aim_velocity hold the DATALINKED TARGET position and
    // velocity estimates — what W13 writes from the launcher's track — NOT a
    // pre-computed intercept. The midcourse law extrapolates the target
    // position with aim_velocity between support updates and computes the
    // intercept itself (predict_intercept) every tick; it never reads the
    // target's true state (the support fields are the datalink, not truth). A
    // writer of aim_point MUST also write last_support_tick, the tick of the
    // support update; left at 0, the extrapolation's elapsed time counts from
    // world tick 0. aim_point doubles as the fixed-point law's stationary aim
    // point, and a zero-norm aim_point is the "no aim" sentinel.
    sim::Vec3 aim_point{};                // midcourse / fixed point (P2)
    sim::Vec3 aim_velocity{};             // midcourse (P2): the target's velocity estimate
    std::uint32_t last_support_tick = 0;  // tick of the last support update
    double drift = 0.0;                   // m, accumulated aim-point error (P2)
    // The fixed direction the aim point is displaced along once support has
    // stopped (drift metres, above). Drawn ONCE from the munition's
    // core::Pcg32 stream (MunitionBody::rng) AT SPAWN and stored (owner
    // decision, W09 P3: track noise now shares the stream, so the one-shot
    // direction is drawn first, at spawn, fixing the stream order before the
    // noise's many draws), so the draw is deterministic and snapshot-safe —
    // never a fresh draw per tick. All-zero (the default) is the "not drawn"
    // sentinel for the kinds that do not use it; the midcourse kind draws it
    // at spawn (a definition that guides, guidance kind midcourse).
    sim::Vec3 drift_direction{};
    // Debug counters (W08), saved so a snapshot load does not reset them:
    // how many ticks the command asked for more than the airframe's
    // g_available, and the largest commanded g so far.
    std::uint32_t saturated_ticks = 0;
    double max_commanded_g = 0.0;

    template <typename S, typename V>
    static void fields(S& s, V&& v) {
        v("phase", s.phase);
        v("accel_command", s.accel_command);
        v("aim_point", s.aim_point);
        v("aim_velocity", s.aim_velocity);
        v("last_support_tick", s.last_support_tick);
        v("drift", s.drift);
        v("drift_direction", s.drift_direction);
        v("saturated_ticks", s.saturated_ticks);
        v("max_commanded_g", s.max_commanded_g);
    }
};

// The proportional-navigation law of the plan, from held state only:
//   a = nav_gain * Vc * (los_rate x los),
// perpendicular to the line of sight, plus the two data options: gravity
// compensation (g0 against the component of gravity perpendicular to the
// velocity) and the target-acceleration term (nav_gain/2 times the
// seeker's estimated target acceleration perpendicular to the los). Vc is
// the seeker's closing speed when it is known (>= 0); a passive seeker's
// unknown closing falls back to the munition's own speed. Pure arithmetic
// on the inputs (DR-02): no division except by a floored speed and by the
// normalised los. This is the whole law the weapons.guidance system runs
// for GuidanceKind::ProNav, and it is the UNSCALED command: the unlock
// gate and the g-limit ramp are not the law's business (the ramp scales
// the lift limit in step_body, not this command — owner decision, W09).
[[nodiscard]] sim::Vec3 pronav_accel(const Guidance& guidance, const MunitionSeeker& track,
                                     const sim::Vec3& velocity, const sim::Vec3& down) noexcept;

// The post-unlock g-limit ramp factor (owner decision, W09): the guidance
// authority ramps in after the unlock, scaling the airframe's lift limit
// (step_body's StepInput::g_ramp), never the command. A pure function of
// the round's age and the definition's unlock/ramp timing, the same
// timing the phase machine's unlock gate uses: 0 during the unlock, ramping
// 0 -> 1 over g_ramp_time after it, 1 thereafter (a zero ramp time means
// full at once). MunitionSystem::step feeds it to step_body; the guidance
// system writes the unscaled command.
[[nodiscard]] double g_ramp_factor(double age, double unlock_time, double g_ramp_time) noexcept;

// ---------------------------------------------------------------------------
// W09 P2 laws. Each is a pure function of its arguments — no wall clock, no
// hidden state, no target true state — so the unit tests drive them directly
// and GuidanceSystem::step owns the per-round state (the phase, the aim-point
// extrapolation, the drift accumulation and the one-shot drift-direction
// draw) around them. All angle -> direction work uses core::dm (DR-02), never
// the platform libm.
// ---------------------------------------------------------------------------

// Predicted intercept of a constant-velocity target — the plan's method: three
// fixed iterations of "time-to-go = range / speed, aim = target position +
// target velocity * time-to-go", started from the target's current position.
// This is live law code: the midcourse law calls it every tick with the
// extrapolated, datalinked target position and velocity (the support fields)
// and the munition's OWN ecef and speed, and steers at the result — so the
// intercept is computed in the law, never read from the support fields and
// never derived from the target's true state (the plan's rule). W13's
// launcher-side support may use it too. `iterations` defaults to the plan's
// three. The speed division is floored. Pure.
//
// Convergence is geometry-dependent, and the plan's 1 % acceptance bar is NOT
// met in general: for a target receding along the line of sight the n-th
// iterate misses the analytic intercept by (v_target / v_munition)^(n+1) of
// the range to it — so e.g. a 600 m/s munition against a 300 m/s receding
// target is still 6.25 % off at n = 3. The acceptance test therefore uses the
// geometry where three iterations are both needed and sufficient (800 vs
// 250 m/s receding: 9.77 % at n = 1, 3.05 % at n = 2, 0.95 % at n = 3) and
// must not be read as a general guarantee.
[[nodiscard]] sim::Vec3 predict_intercept(sim::Vec3 munition_position, double munition_speed,
                                          sim::Vec3 target_position, sim::Vec3 target_velocity,
                                          int iterations = 3) noexcept;

// Midcourse law (owner ruling, Option A): `target_position` and
// `target_velocity` are the datalinked target estimates the support fields
// hold — the caller extrapolates the position with the target velocity between
// updates and displaces it by the drift — NOT an intercept. The law computes
// the intercept itself with predict_intercept, from the munition's own ecef
// and speed, and steers by proportional navigation against that intercept
// point (the line-of-sight rate is the rotation the munition's own motion
// produces). It never reads the target's true state. Loft: while the range to
// the intercept exceeds the first entry of the definition's loft table, the
// table's climb angle is commanded as the desired flight path angle above the
// local horizontal — an added steering term (non-zero even when ProNav is at
// rest on a collision course), not a rotation of the ProNav command — so a
// long-range round lofts instead of running straight at the point; as range
// falls below the first entry, or the table's climb reaches zero, the term
// fades to direct pursuit. The gate is a step, not a blend: a table whose first
// entry is a non-zero climb angle cuts the loft term in one step as the range
// crosses the first entry (the shipped tables start at 0 rad, so they fade
// smoothly). An empty table flies direct. Pure.
[[nodiscard]] sim::Vec3 midcourse_accel(const Guidance& guidance, sim::Vec3 target_position,
                                        sim::Vec3 target_velocity, sim::Vec3 munition_position,
                                        const sim::Vec3& velocity, const sim::Vec3& down) noexcept;

// Fixed-point law: proportional navigation against a stationary aim point (a
// glide munition's fixed coordinates), plus the optional impact-angle bias —
// an added dive-steering term (non-zero even when ProNav is at rest on a
// collision course) that pushes the velocity toward the local down, steepening
// the final dive in proportion to `impact_angle_bias` radians. Zero bias (the
// default) is no bias. Pure.
[[nodiscard]] sim::Vec3 fixed_point_accel(const Guidance& guidance, sim::Vec3 aim_point,
                                          sim::Vec3 munition_position, const sim::Vec3& velocity,
                                          const sim::Vec3& down) noexcept;

// Laser-home law: either proportional navigation on the spot (!bang_bang, the
// seeker's track is the spot) or bang-bang — `full_command` toward the spot
// whenever the pointing error exceeds the dead band, nothing inside it
// (bang_bang). The bang-bang mode wastes energy on purpose; which one runs is
// a data choice (Guidance::bang_bang). Pure.
[[nodiscard]] sim::Vec3 laser_home_accel(const Guidance& guidance, const MunitionSeeker& track,
                                         const sim::Vec3& velocity, const sim::Vec3& down,
                                         double full_command) noexcept;

// Track noise (docs/plans/W09-guidance-laws.md "Track noise"; optional,
// default 0). A seeker writer that has just refreshed a track calls this with
// the munition's stream (MunitionBody::rng — DR-02: the saved per-round
// core::Pcg32, never a fresh or wall-clock source) and the track it just
// wrote. When `track_noise > 0` it adds a small angular error to `los_rate`:
// a uniformly drawn direction in the plane perpendicular to `los` with a
// signed magnitude drawn from the stream, scaled up as the range falls below
// `track_noise_range` (below that range the target stops being a point; the
// growth is 1/r, capped at 16x so a degenerate range cannot blow the error
// up). `track_noise` 0 is a no-op that does NOT advance the stream, so every
// existing test and golden is unchanged. The draw is deterministic and
// snapshot-safe: the stream is the munition's saved field, so a replay
// reproduces the noise exactly. W10/W13's real seekers call the same helper
// at their updates; in P3 the test-side truth seeker (tests/) is the only
// writer, so it is the only caller — the draw lives here, in the library, so
// every seeker writer shares one convention.
//
// A seeker that cannot measure range must leave the definition's
// `track_noise_range` at 0. `range` defaults to 0.0 with no unknown sentinel
// (unlike `closing`), which the scaler reads as "inside the noise range" and
// pins at the 16x cap — silent maximum noise on a seeker with no range idea.
// W10's IR and W13's unsupported semi-active both cannot measure range.
void apply_track_noise(const Guidance& guidance, MunitionSeeker& track, core::Pcg32& rng) noexcept;

// The guidance system. One object per world, created in setup code before
// the MunitionSystem (registration order inside the Physics group is
// execution order: weapons.guidance must run before weapons.dynamics, so
// the command written here is the one the dynamics system reads in the
// same tick); it registers the weapons components (register_components)
// and the Physics system "weapons.guidance". It holds references only (the
// environment and the library must outlive it and the world's steps) and
// keeps nothing between steps, so it has nothing to restore after a
// snapshot load. The step looks up library[body.type] and throws for a
// type the library lacks, like MunitionSystem::step.
class GuidanceSystem {
public:
    GuidanceSystem(sim::World& world, const world::Environment& env, const WeaponLibrary& library);
    GuidanceSystem(const GuidanceSystem&) = delete;
    GuidanceSystem& operator=(const GuidanceSystem&) = delete;
    GuidanceSystem(GuidanceSystem&&) = delete;
    GuidanceSystem& operator=(GuidanceSystem&&) = delete;
    ~GuidanceSystem() = default;

    // Where the step leaves its Destroyed events (the LostTarget
    // self-destruct). Null, the default, means no sink. Not sim state: not
    // saved, not hashed. The buffer must outlive the world's steps.
    void set_event_sink(sim::EventBuffer* sink) noexcept { events_ = sink; }

    // One Physics tick; registered as the system, public for tests.
    void step(sim::World& world);

private:
    const world::Environment& env_;
    const WeaponLibrary& library_;
    sim::EventBuffer* events_ = nullptr;
};

}  // namespace viper::weapons
