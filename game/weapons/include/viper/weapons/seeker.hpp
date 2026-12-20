// The basic infrared seeker: the weapons.seekers Systems system that writes
// MunitionSeeker for real (docs/plans/W10-infrared-seeker.md).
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
//  2. Signal: heat x aspect blend / range^2 — the simple form of
//     sensors::ir_signal: no atmospheric loss, no skin heating, no clutter.
//     Lockable when strictly above the definition's ir_sensitivity. The aspect
//     blend is world::aspect_weights x world::blend, the same helpers
//     ir_signal uses: rear (tail) hot, front (nose) weak, linear in angle.
//  3. Pick: in Search the strongest lockable candidate enters Track
//     immediately; in Track the current target is kept while it stays
//     lockable and in view — the seeker never switches to another source
//     while tracking. Both paths evaluate candidates through the same gate
//     chain (one order, one place), so W10b's centroid has a single hook.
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
//  5. Output: los = axis, los_rate = the axis's change per update (no filter —
//     track_tau is a W10b factor), range = 0 and closing = -1 (a passive IR
//     seeker does not range; the target distance is computed internally for
//     the signal formula only and is never reported as a measurement;
//     guidance falls back to the munition's own speed for the unknown
//     closing). signal and threshold are stored for telemetry.
//  6. Loss: the target not lockable -> Off, cause kSignal; out of the field
//     of view -> Off, cause kFov; terrain-masked -> Off, cause kMasked. Off is
//     terminal in W10 (no Memory, no re-acquisition): guidance's existing
//     ballistic entry (Off with no aim point) takes the round from there —
//     the seeker owns its state, there is no ballistic latch (W09 C1).
//
// The timer contract (guidance.hpp) is honoured: every state change sets
// state_since_tick to the tick of the change. spawn_munition sets the Search
// entry at launch, with the axis on boresight (the launch attitude's body x,
// the jet's nose).
//
// Switched off for W10 (the W10b doors, all kept open): Memory and
// re-acquisition (memory_time, reacquire_time unused), the tracking filter
// (track_tau ignored — los_rate is the raw per-update change), the sun and hot
// ground (ir_sun_*, ir_ground_clutter_* unused; the threshold is the plain
// sensitivity), atmospheric loss (ir_atmosphere_loss unused), several blended
// sources and flares (candidates are already a list; Track picks one from it),
// head run time (run_time ignored) and the search scan (search_half_angle
// unused: Search is the same field of view around the body axis — the caged
// head rides boresight; a scan pattern is added on top of it in W10b).
// activation_range is also unused — the basic seeker sees at any
// range and the signal formula carries the 1/r^2 falloff. The data file
// carries every key of the full model, so W10b changes no file format.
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

namespace viper::weapons {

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
