// The infrared seeker (W10 state machine, W10b signal model): the
// weapons.seekers Systems system that writes MunitionSeeker for real
// (docs/plans/W10-infrared-seeker.md).
//
// Until W10 the only writer of MunitionSeeker was the test-side truth seeker;
// W09's guidance read it but nothing produced it. This is the first real
// seeker: a passive IR (heat) seeker — "the same state machine and the same
// data fields as the full model (W10b), with most factors switched off". W10b
// and W13 build on this code; nothing here is thrown away.
//
// Each update (100 Hz, RateGroup::Systems — guidance holds the values between
// updates, zero-order hold, and the Systems group runs before Physics, so a
// track written here is the one guidance reads in the same tick), per munition
// in flight whose definition carries an infrared seeker:
//
//  1. Candidates: entities with Signature whose category passes the
//     definition's target_categories mask (KESTREL: Air only, so it ignores
//     other missiles and ground objects), other than the launcher and the
//     munition itself, inside the field of view around the seeker axis, with
//     line of sight (env.line_of_sight). In Search the axis IS the body axis
//     (owner decision, W10 P1): the head rides boresight until lock (below).
//  2. Signal: sensors::ir_signal (W10b P1) — (heat x aspect blend + skin heat)
//     x atmospheric loss x weather transmission (1 today) / range^2. Lockable when strictly above
//     sensors::ir_threshold: the ir_sensitivity times the clutter of the
//     ground the look ray meets behind the source. The aspect blend is
//     rear (tail) hot, front (nose) weak, linear in angle.
//  3. Pick: in Search the strongest lockable candidate enters Track
//     immediately; in Track the head aims at the signal-weighted centroid of
//     every lockable candidate in view (direction only), plus the sun as a
//     pseudo-source while it is inside the head's sun cone (W10b P2). The
//     target is the strongest contributor; the sun is never the target.
//     Both paths evaluate candidates through the same gate chain.
//  4. Move the head: in Search the head rides the body axis (body_axis) — a
//     real airframe-mounted, non-stabilised seeker's gimbal is body-
//     referenced and sits caged on boresight with no track; it does not hold
//     the launch direction inertially while the body turns away. At
//     acquisition the axis slews from boresight onto the target at no more
//     than track_rate_limit rad/s (scaled by the 100 Hz dt) and stops at
//     gimbal_limit from the body axis (W05: a missile pulling hard has less
//     gimbal on the inside of the turn) — no one-update snap, and los_rate
//     reflects the clamped turn. W10b's search scan is boresight + a scan
//     pattern, added where the Search head is resolved.
//  5. Output: los = axis, los_rate = the axis's change per update,
//     first-order filtered with track_tau (W10b P3: the exact discrete form
//     of the continuous lag dy/dt = (x - y)/tau, the filter state the
//     previously written los_rate; track_tau <= 0 is passthrough — the W10
//     door), range = 0 and closing = -1 (a passive IR seeker does not range;
//     the target distance is computed internally for the signal formula only
//     and is never reported as a measurement; guidance falls back to the
//     munition's own speed for the unknown closing). signal and threshold
//     are stored for telemetry.
//  6. Loss (no source lockable in view): the held target not lockable ->
//     cause kSignal; terrain-masked -> kMasked; out of the field of view ->
//     kFov, or kSun when the sun in the sun cone was at least as strong as
//     the target (it dragged the head off). The lost Track enters Memory
//     (W10b P3, the plan's step 6): the cause is recorded at the entry and
//     held, the target and the held track stay for guidance to hold, and the
//     head coasts on the last track for memory_time — the axis keeps turning
//     at the constant last rate, and the held los_rate keeps the entry rate;
//     guidance decays it statelessly when it reads a Memory track (the plan's
//     "guidance keeps the last los_rate decaying to zero over that time").
//     A lockable re-entry of the held target after reacquire_time
//     (a recovery delay from the loss) returns to Track — the cause clears;
//     only the held target re-acquires, Memory is a coast, not a search.
//     Otherwise Memory expires to Off — terminal, exactly as W10's loss was:
//     guidance's existing ballistic entry (Off with no aim point) takes the
//     round from there, the seeker owns its state, there is no ballistic
//     latch (W09 C1). memory_time 0 is the W10 door: no Memory phase, the
//     loss goes straight to Off.
//  7. Run time (W10b P3): after run_time seconds of flight the head is
//     spent — Off, terminal, however it got there; the loss cause is not
//     touched (spend is not a loss). run_time 0 is unlimited (the W10 door).
//
// The timer contract (guidance.hpp) is honoured: every state change sets
// state_since_tick to the tick of the change. The Memory expiry and the
// re-acquisition gate read the same ticks_for convention as guidance's
// memory timer (shared in weapons_internal.hpp), so the seeker's Memory ->
// Off and guidance's memory-expiry ballistic agree on the tick when a seeker
// update lands on it; guidance.hpp documents the accepted one-update
// subtlety. spawn_munition sets the Search entry at launch, with the axis on
// boresight (the launch attitude's body x, the jet's nose).
//
// Switched off (the W10b doors, all kept open): flares (W12; hot ground and
// atmospheric loss are on since W10b P1, several blended sources and the sun
// since W10b P2, Memory and re-acquisition, the tracking filter and the head
// run time since W10b P3) and the search scan (search_half_angle
// unused: Search is the same field of view around the body axis — the caged
// head rides boresight; a scan pattern is added on top of it in W10b).
// activation_range is also unused — the basic seeker sees at any
// range and the signal formula carries the 1/r^2 falloff. The data file
// carries every key of the full model, so W10b changes no file format.
//
// The imaging seeker (W16, SeekerKind::ImagingInfrared) has its own step
// (step_imaging in seeker.cpp): Search rides the body axis and takes the
// lockable candidate nearest the MunitionGuidance aim point within
// imaging.search_radius, Track writes direction plus the measured range
// from seeker height and depression angle, and loss enters its own
// Memory/re-acquisition (not update_memory). See step_imaging.
//
// The semi-active seeker (W13, SeekerKind::RadarSemiActive) runs the same
// state machine with detectability replaced by illumination: a radar-kind
// emitter on, with Designation kIlluminate on the candidate, and the
// bistatic geometry closing (passive: range 0, closing -1; illumination
// loss enters Memory with kSupportLost). The anti-radiation seeker (W13,
// SeekerKind::AntiRadiation) homes on the strongest emitter above threshold
// instead of a reflected return, writes the last measured emitter position
// into the guidance aim point, and never expires Memory (fixed-point drift
// until run_time). The laser seeker (W14) and imaging seeker (W16) have
// their own steps (laser_step / step_imaging).
//
// The active radar seeker (W13, SeekerKind::RadarActive) runs the same state
// machine beside it: the same candidate filter, head slew, gimbal clamp,
// track filter, Memory coast and re-acquisition, with a radar signal model
// (detectable = beam, gimbal, line of sight, range <= radar_range of the
// aspect rcs, not notched), an activation gate (radiates inside
// activation_range of the aim point, or after the support has been silent for
// three support intervals; dark Search standby before that), a scan cone
// about the aim point that ends Off with a loss cause after one search_time,
// and a Track that measures range and closing rate. See step_radar in
// seeker.cpp; multipath (Track, vertical plane), decoy (chaff) candidates
// and the wrong-aircraft hazard (every non-launcher entity admitted by
// target_categories, side not exempt) are built there.
//
// Track noise (W09 C2): every track update calls apply_track_noise with the
// munition's saved stream (MunitionBody::rng — DR-02) and the definition's
// track_noise. A range-blind seeker must leave the definition's
// track_noise_range at 0: with range 0 the 1/r scaler would pin the error at
// its 16x cap (the C2 footgun). KESTREL carries 0.
#pragma once

#include <viper/sim/world.hpp>
#include <viper/weapons/library.hpp>
#include <viper/world/environment.hpp>

#include <cstdint>
#include <optional>

namespace viper::weapons {

// Is this source's category one the seeker's target_categories mask admits?
// The one definition both the in-flight candidate filter (seeker.cpp's
// is_candidate) and the pre-launch rail seeker (flight's update_rail_seeker)
// run, so the two cannot drift (review 160 M1): a lock the in-flight seeker
// would drop at its first update is no lock. Categories are world::category
// values (0 to 7); a category outside the mask's bits never matches.
[[nodiscard]] constexpr bool category_admitted(std::uint8_t category, std::uint8_t mask) noexcept {
    return category < 8 && (mask & static_cast<std::uint8_t>(1u << category)) != 0;
}

// The imaging seeker's aim-point gate and pick order, the one definition both
// the in-flight Search and the pre-launch rail seeker run: nothing for a
// candidate further than search_radius from the aim point, else the value to
// minimise (distance to the aim point; without one, range from the sensor).
[[nodiscard]] std::optional<double> imaging_rank(const sensors::ImagingParams& p,
                                                 const std::optional<sim::Vec3>& aim,
                                                 const sim::Vec3& sensor,
                                                 const sim::Vec3& candidate) noexcept;

// The seeker system. One object per world, created in setup code before the
// GuidanceSystem (the Session declares it before guidance: member order is
// construction order, and the systems register in it — the Systems group runs
// before the Physics group regardless, so the seekers' track reaches guidance
// in the same tick either way, but the declaration order reads like the data
// flow). It registers the weapons components (register_components) and the
// Systems system "weapons.seekers". It holds references only (the environment
// and the library must outlive it and the world's steps) and keeps nothing
// between steps, so it has nothing to restore after a snapshot load. The step
// looks up library[body.type] and throws for a type the library lacks, like
// the other weapons systems.
class SeekerSystem {
public:
    SeekerSystem(sim::World& world, const world::Environment& env, const WeaponLibrary& library);
    SeekerSystem(const SeekerSystem&) = delete;
    SeekerSystem& operator=(const SeekerSystem&) = delete;
    SeekerSystem(SeekerSystem&&) = delete;
    SeekerSystem& operator=(SeekerSystem&&) = delete;
    ~SeekerSystem() = default;

    // One Systems tick (100 Hz); registered as the system, public for tests.
    void step(sim::World& world);

private:
    const world::Environment& env_;
    const WeaponLibrary& library_;
};

}  // namespace viper::weapons
