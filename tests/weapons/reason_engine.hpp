// The miss-reason derivation (W08 P1, extended in W08 P4): the runner's
// reason logic, factored out of tests/weapons/scenario_runner.cpp so a unit
// test can check it without building the whole scenario — the same shape
// scenario_seeds.hpp (the seed selection) and trace_engine.hpp (the --trace
// dump) take. Header-only like those: one implementation, driven by the
// runner (tests/weapons/scenario_runner.cpp) and by the acceptance test
// (tests/unit/test_reason.cpp), so the two cannot disagree.
//
// The reason is derived from logged state, never guessed (the plan's rule).
// W08 P1 derived what the sim's logged state alone gives — the end reason,
// the GroundImpact event, the segment walk's closing figures — and reported
// the rest (overload, fov, notch, ...) as a named gap. W08 P4 adds the
// munition's MunitionDebug component (game/weapons, world::component 38):
// the per-tick counters the plan's debug component keeps — saturated-g
// ticks, minimum closing speed, lock-loss cause — which the scenario runner
// reads (through the Track snapshot) to derive `overload` and to refine a
// lost-target end into `fov`/`masked`. A munition without the component (an
// older save, or a round built without one) carries DebugCounters::present
// false and derives exactly as it did in P1: the counters are never read.
//
// The ordering below is deterministic and documented (the runner's header
// carries the same table). P1 review W4's discipline is kept: the raw ends
// come before the energy heuristic — a lost-target or dud round that never
// closed is reported as itself, not folded into energy.
#pragma once

#include <viper/weapons/guidance.hpp>  // loss_cause::* — the lock-loss causes
#include <viper/weapons/munition.hpp>  // end_reason::* — the flight's ends

#include <cstdint>
#include <string>

namespace viper::scenario::reason {

// The closest approach slower than this is "too slow to threaten" (the
// energy reason). P1's constant, moved here with the derivation.
inline constexpr double kTooSlowAtCaMs = 100.0;

// W08 P4: the plan's overload threshold — "wanted more g than available for
// longer than a threshold". The munition's debug component counts the ticks
// it wanted more g than the airframe had (MunitionDebug::saturated_g_ticks,
// one count per Physics tick, 400 Hz); a miss whose count reaches this many
// ticks — one second of saturation in total — is reported as overload. The
// plan names no number; this is the runner's: a terminal manoeuvre that
// saturates for a fraction of a second is normal, a full second of
// saturation in total is the round asking for authority it does not have.
inline constexpr std::uint32_t kOverloadSaturatedTicks = 400;

// The debug counters the derivation reads: MunitionDebug's fields, as the
// runner snapshots them at the munition's end. `present` is false when the
// munition carries no MunitionDebug — and the derivation then behaves
// exactly as it did before the component existed (P1): the saturated-g count
// and the loss cause are never read, so an older save's verdicts are
// unchanged.
struct DebugCounters {
    bool present = false;
    std::uint32_t saturated_g_ticks = 0;
    // loss_cause::* (guidance.hpp); 0 is kNone: no loss recorded.
    std::uint8_t lock_loss_cause = 0;
};

// What the derivation needs of the run: the outcome, the munition's end, the
// segment walk's closing figures and the debug counters. The runner fills
// this from its ShotResult and Track; the unit test fills it directly.
struct ReasonInput {
    bool outcome_hit = false;
    std::uint8_t end_reason = 0;  // MunitionBody::end_reason (end_reason::*)
    double best_closing = 0.0;    // the best closing rate over the flight (<= 0: never closed)
    double ca_speed = 0.0;        // the munition's speed at the closest approach, m/s
    bool ground_impact = false;   // a GroundImpact event for this munition
    DebugCounters debug;
};

// The miss reason, from state the sim already logs — never guessed. The
// ordering, in full (the precedence is pinned by the unit test):
//
//  1. none        a hit: no miss to explain — whatever the counters say.
//  2. slow        the munition's own end (kSlow: below its min_speed).
//  3. The raw ends, before any heuristic (P1 review W4):
//       lost_target   the kLostTarget end. W08 P4 refines it with the debug
//                     component's lock-loss cause when the component is
//                     present: the seeker's recorded kFov reads as fov (the
//                     target left the seeker's view), its kMasked as masked
//                     (terrain broke the line of sight), its kSun as sun (the
//                     sun's pull dragged the head off; W10b P6), its kNotch as
//                     notch, its kSupportLost as support_lost and its kRange
//                     as range (never detected; W13 P3). kSignal
//                     refines nothing — it does not say which weakness lost
//                     the lock (range, aspect, a decoy, a notch), and naming
//                     one would be a guess — and kNone (or no component)
//                     leaves the raw name. The refinement refines the
//                     lost-target end only: a round that lost lock and then
//                     hit the ground is reported as ground, the end that
//                     ended it.
//       dud           the kDud end, as itself.
//       steps         the kSteps end, as itself.
//  4. overload    W08 P4: the component present and its saturated-g tick
//                 count at or above kOverloadSaturatedTicks — the round
//                 wanted more g than the airframe had for longer than the
//                 threshold. Before the energy heuristic: the counters are
//                 the sharper diagnosis of an energy-family miss (the round
//                 asked for authority it did not have), so a saturated round
//                 is never reported as mere energy. Not for an in-air fuze:
//                 a kFuzed end without a ground impact is item 8 (fuze),
//                 never overload — the round reached its fuze and burst, so
//                 g was not what failed. Ground and timeout ends are still
//                 overload when the count is at the threshold.
//  5. energy      the range never fell (the best closing rate over the
//                 flight was not positive — "never closed" and "closed at
//                 exactly 0" are the same case), or the munition was too
//                 slow at the closest approach (under kTooSlowAtCaMs).
//                 P1's rule, unchanged.
//  6. ground      it hit the ground (a GroundImpact event, or the kGround
//                 end).
//  7. timeout     the dynamics' kTimeout end (max_flight_time).
//  8. fuze        the kFuzed end without a ground impact: it burst in the
//                 air and the target survived the burst. Reported as fuze
//                 even when the g count saturated (item 4 skips it).
//  9. unfinished  a round still flying when the tick cap hit.
//
// A reason the derivation does not produce is never invented: the runner's
// expect check names the gap (the "cannot derive" note) and evaluates against
// what was derived.
inline std::string derive_reason(const ReasonInput& in) {
    if (in.outcome_hit) {
        return "none";  // a hit: no miss to explain
    }
    if (in.end_reason == weapons::end_reason::kSlow) {
        return "slow";
    }
    // The ends that are not classified come before the heuristics: a
    // lost-target or dud round that never closed (or was slow at the closest
    // approach) is reported as itself, not folded into energy (W4).
    switch (in.end_reason) {
        case weapons::end_reason::kLostTarget:
            // W08 P4: the lost-target end, refined by the seeker's recorded
            // loss cause when the debug component has one. kFov, kMasked, kDecoy,
            // kSun, kNotch, kSupportLost and kRange name the cause; kSignal and kNone (and an
            // absent component) leave the raw name — kSignal does not say which weakness lost the
            // lock, and the derivation never guesses.
            if (in.debug.present) {
                if (in.debug.lock_loss_cause == weapons::loss_cause::kFov) {
                    return "fov";
                }
                if (in.debug.lock_loss_cause == weapons::loss_cause::kMasked) {
                    return "masked";
                }
                if (in.debug.lock_loss_cause == weapons::loss_cause::kSun) {
                    return "sun";
                }
                if (in.debug.lock_loss_cause == weapons::loss_cause::kDecoy) {
                    return "decoy";
                }
                if (in.debug.lock_loss_cause == weapons::loss_cause::kNotch) {
                    return "notch";
                }
                if (in.debug.lock_loss_cause == weapons::loss_cause::kSupportLost) {
                    return "support_lost";
                }
                if (in.debug.lock_loss_cause == weapons::loss_cause::kRange) {
                    return "range";
                }
            }
            return "lost_target";
        case weapons::end_reason::kDud: return "dud";
        case weapons::end_reason::kSteps: return "steps";
        default: break;
    }
    // W08 P4: overload — the round wanted more g than it had for longer than
    // the threshold. The counters are read only when the component is
    // present (an older save derives as in P1).
    // An in-air fuze is not overload: the round got to its fuze and burst,
    // the target survived the burst, so g was not what failed (owner ruling).
    if (in.debug.present && in.debug.saturated_g_ticks >= kOverloadSaturatedTicks &&
        !(in.end_reason == weapons::end_reason::kFuzed && !in.ground_impact)) {
        return "overload";
    }
    // best_closing is initialised to 0.0, so "never closed" and "closed at
    // exactly 0" are the same case: the rule below is "was not positive".
    if (in.best_closing <= 0.0) {
        return "energy";  // the range never fell: it never closed
    }
    if (in.ca_speed < kTooSlowAtCaMs) {
        return "energy";  // too slow at the closest approach to threaten
    }
    if (in.ground_impact || in.end_reason == weapons::end_reason::kGround) {
        return "ground";
    }
    if (in.end_reason == weapons::end_reason::kTimeout) {
        return "timeout";
    }
    if (in.end_reason == weapons::end_reason::kFuzed) {
        return "fuze";  // burst in the air, target survived
    }
    return "unfinished";  // a round still flying when the tick cap hit
}

}  // namespace viper::scenario::reason