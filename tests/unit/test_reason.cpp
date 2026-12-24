// The miss-reason derivation (W08 P4): the reason engine the scenario runner
// drives (tests/weapons/reason_engine.hpp), checked here directly — the same
// shape test_scenario_seeds.cpp takes for the seed selection and
// test_trace.cpp for the trace dump. The reason is derived from logged state,
// never guessed (the plan's rule); these tests pin the derivation's
// ordering, its threshold, and — the W08 P4 additions — that the MunitionDebug
// component's counters are read only when the component is present, so a
// munition of an older save derives exactly as it did in P1.
//
// The tests are written to be mutation-resistant: each one pins a specific
// ordering or boundary, so moving a check, flipping a comparison, or reading
// the counters when the component is absent fails a named case.
#include "../weapons/reason_engine.hpp"
#include "test_harness.hpp"

#include <cstdint>
#include <string>

namespace {

using viper::scenario::reason::derive_reason;
using viper::scenario::reason::ReasonInput;
// end_reason and loss_cause are namespaces of constants (munition.hpp,
// guidance.hpp), so they are aliased, not using-declared.
namespace er = viper::weapons::end_reason;
namespace lc = viper::weapons::loss_cause;

// The runner's constants, named for the tests (the engine owns the values).
constexpr double kTooSlow = viper::scenario::reason::kTooSlowAtCaMs;
constexpr std::uint32_t kOverload = viper::scenario::reason::kOverloadSaturatedTicks;

// A miss that closed and was fast enough at the closest approach, so the
// end-based reasons (ground/timeout/fuze/unfinished) decide, with no debug
// component. The energy heuristic is deliberately not in play.
ReasonInput closed_fast_miss(std::uint8_t end) {
    ReasonInput in;
    in.end_reason = end;
    in.best_closing = 50.0;  // the range fell: it closed
    in.ca_speed = 500.0;     // fast at the closest approach
    return in;
}

}  // namespace

VIPER_TEST("reason: a hit is none, whatever the counters say") {
    // A hit is "none" — no miss to explain — even with a saturated round and
    // a recorded fov loss. The hit check is first; nothing downstream of it
    // can change the answer.
    ReasonInput in;
    in.outcome_hit = true;
    in.end_reason = er::kNone;
    in.best_closing = 0.0;  // would be energy ...
    in.ca_speed = 0.0;
    in.debug.present = true;
    in.debug.saturated_g_ticks = 999'999;  // ... would be overload ...
    in.debug.lock_loss_cause = lc::kFov;   // ... would be fov
    CHECK(derive_reason(in) == "none");
}

VIPER_TEST("reason: slow and the raw ends come before the heuristics (W4)") {
    // kSlow is the munition's own end: "slow", not a heuristic.
    ReasonInput slow = closed_fast_miss(er::kSlow);
    slow.best_closing = 0.0;  // even with the energy figures in play
    slow.ca_speed = 0.0;
    CHECK(derive_reason(slow) == "slow");

    // The raw ends come before the energy heuristic (P1 review W4): a
    // lost-target round that never closed (best_closing <= 0) is reported as
    // itself, not folded into energy. A lost-target round that was too slow
    // at the closest approach is the same.
    ReasonInput lost = closed_fast_miss(er::kLostTarget);
    lost.best_closing = 0.0;  // never closed: energy's first rule
    lost.ca_speed = 0.0;      // too slow: energy's second rule
    CHECK(derive_reason(lost) == "lost_target");

    // kDud and kSteps likewise: themselves, not energy, even with the energy
    // figures in play.
    ReasonInput dud = closed_fast_miss(er::kDud);
    dud.best_closing = 0.0;
    dud.ca_speed = 0.0;
    CHECK(derive_reason(dud) == "dud");
    ReasonInput steps = closed_fast_miss(er::kSteps);
    steps.best_closing = 0.0;
    steps.ca_speed = 0.0;
    CHECK(derive_reason(steps) == "steps");
}

VIPER_TEST("reason: the debug component refines a lost-target end into its loss cause") {
    // W08 P4: a lost-target end is refined by the seeker's recorded loss
    // cause when the debug component is present. kFov reads as fov, kMasked
    // as masked, and (W10b P6) kSun as sun; kSignal refines nothing (it does
    // not say which weakness lost the lock — naming one would be a guess),
    // and kNone leaves the raw name.
    ReasonInput fov = closed_fast_miss(er::kLostTarget);
    fov.debug.present = true;
    fov.debug.lock_loss_cause = lc::kFov;
    CHECK(derive_reason(fov) == "fov");

    ReasonInput masked = closed_fast_miss(er::kLostTarget);
    masked.debug.present = true;
    masked.debug.lock_loss_cause = lc::kMasked;
    CHECK(derive_reason(masked) == "masked");

    // W10b P6: the sun's pull dragged the head off the target — the kSun
    // cause now reads as sun instead of the raw lost_target.
    ReasonInput sun = closed_fast_miss(er::kLostTarget);
    sun.debug.present = true;
    sun.debug.lock_loss_cause = lc::kSun;
    CHECK(derive_reason(sun) == "sun");

    ReasonInput decoy = closed_fast_miss(er::kLostTarget);
    decoy.debug.present = true;
    decoy.debug.lock_loss_cause = lc::kDecoy;
    CHECK(derive_reason(decoy) == "decoy");

    // W13 P3: the radar seekers' causes read as themselves.
    const struct {
        std::uint8_t cause;
        const char* want;
    } radar_causes[] = {
        {lc::kNotch, "notch"}, {lc::kSupportLost, "support_lost"}, {lc::kRange, "range"}};
    for (const auto& c : radar_causes) {
        ReasonInput in = closed_fast_miss(er::kLostTarget);
        in.debug.present = true;
        in.debug.lock_loss_cause = c.cause;
        CHECK(derive_reason(in) == c.want);
        // Only where the component is present, and only for the lost-target end.
        in.debug.present = false;
        CHECK(derive_reason(in) == "lost_target");
        in.debug.present = true;
        in.end_reason = er::kGround;
        in.ground_impact = true;
        CHECK(derive_reason(in) == "ground");
    }

    // kSignal: the lock was lost to something, but the seeker does not say
    // which weakness — the raw name stands, not a guessed refinement.
    ReasonInput signal = closed_fast_miss(er::kLostTarget);
    signal.debug.present = true;
    signal.debug.lock_loss_cause = lc::kSignal;
    CHECK(derive_reason(signal) == "lost_target");

    // kNone: no loss recorded (the round ended ballistic some other way, e.g.
    // a memory lock past expiry). The raw name stands.
    ReasonInput none = closed_fast_miss(er::kLostTarget);
    none.debug.present = true;
    none.debug.lock_loss_cause = lc::kNone;
    CHECK(derive_reason(none) == "lost_target");

    // The refinement refines the lost-target end only: a round that lost lock
    // (cause recorded) and then hit the ground is reported as ground — the
    // end that ended it — not refined to fov.
    ReasonInput ground = closed_fast_miss(er::kGround);
    ground.ground_impact = true;
    ground.debug.present = true;
    ground.debug.lock_loss_cause = lc::kFov;
    CHECK(derive_reason(ground) == "ground");
}

VIPER_TEST("reason: the counters are read only when the component is present") {
    // The W08 P4 rule: a munition without the debug component (an older save,
    // or a round built without one) derives exactly as it did in P1. The
    // counters are never read when `present` is false, so corrupting them
    // cannot change the answer.
    //
    // A lost-target end with the component absent: the raw name, whatever the
    // (unread) cause says.
    ReasonInput lost_absent = closed_fast_miss(er::kLostTarget);
    lost_absent.debug.present = false;
    lost_absent.debug.lock_loss_cause = lc::kFov;   // unread
    lost_absent.debug.saturated_g_ticks = 999'999;  // unread
    CHECK(derive_reason(lost_absent) == "lost_target");

    // The same input with the component present and the cause cleared reads
    // the same way — proving the difference is `present`, not the values.
    ReasonInput lost_present_zero = closed_fast_miss(er::kLostTarget);
    lost_present_zero.debug.present = true;
    lost_present_zero.debug.lock_loss_cause = lc::kNone;
    lost_present_zero.debug.saturated_g_ticks = 0;
    CHECK(derive_reason(lost_present_zero) == "lost_target");
    CHECK(derive_reason(lost_absent) == derive_reason(lost_present_zero));

    // A saturated round with the component absent: the count is unread, so
    // the energy figures decide (it never closed -> energy), not overload.
    ReasonInput sat_absent = closed_fast_miss(er::kNone);
    sat_absent.best_closing = 0.0;  // never closed: energy's first rule
    sat_absent.ca_speed = 0.0;
    sat_absent.debug.present = false;
    sat_absent.debug.saturated_g_ticks = 999'999;  // unread
    CHECK(derive_reason(sat_absent) == "energy");
}

VIPER_TEST("reason: overload from the saturated-g ticks at the threshold") {
    // W08 P4: the component present and the saturated-g count at or above the
    // threshold is overload — the round wanted more g than the airframe had
    // for longer than the threshold. Overload comes before the energy
    // heuristic (the counters are the sharper diagnosis), so a saturated round
    // that never closed is overload, not energy.
    ReasonInput over = closed_fast_miss(er::kNone);
    over.best_closing = 0.0;  // never closed: energy's first rule
    over.ca_speed = 0.0;      // too slow: energy's second rule
    over.debug.present = true;
    over.debug.saturated_g_ticks = kOverload;  // exactly at the threshold
    CHECK(derive_reason(over) == "overload");

    // One tick below the threshold is not overload: the energy figures decide.
    ReasonInput under = over;
    under.debug.saturated_g_ticks = kOverload - 1;
    CHECK(derive_reason(under) == "energy");

    // Above the threshold: overload.
    ReasonInput above = over;
    above.debug.saturated_g_ticks = kOverload + 1;
    CHECK(derive_reason(above) == "overload");

    // Overload beats the ground and timeout ends (the documented ordering: the
    // counters are read before those are considered). An in-air fuze is the
    // exception: the round burst, so it reports fuze, not overload.
    ReasonInput over_ground = closed_fast_miss(er::kGround);
    over_ground.ground_impact = true;
    over_ground.debug.present = true;
    over_ground.debug.saturated_g_ticks = kOverload;
    CHECK(derive_reason(over_ground) == "overload");

    ReasonInput over_timeout = closed_fast_miss(er::kTimeout);
    over_timeout.debug.present = true;
    over_timeout.debug.saturated_g_ticks = kOverload;
    CHECK(derive_reason(over_timeout) == "overload");

    ReasonInput over_fuze = closed_fast_miss(er::kFuzed);
    over_fuze.debug.present = true;
    over_fuze.debug.saturated_g_ticks = kOverload;
    CHECK(derive_reason(over_fuze) == "fuze");

    // Corrupting the count down below the threshold changes the reason away
    // from overload (the energy figures decide) — the counter is really read.
    ReasonInput corrupt = over;
    corrupt.debug.saturated_g_ticks = kOverload - 1;
    CHECK(derive_reason(corrupt) == "energy");
    CHECK(derive_reason(corrupt) != derive_reason(over));
}

VIPER_TEST("reason: the energy rule is unchanged (P1)") {
    // P1's energy rule, pinned so W08 P4 did not move it:
    //   the range never fell (the best closing rate was not positive), or
    //   the munition was too slow at the closest approach (under kTooSlow).
    // "Never closed" and "closed at exactly 0" are the same case: the rule is
    // "was not positive".
    ReasonInput never = closed_fast_miss(er::kNone);
    never.best_closing = 0.0;  // closed at exactly 0: still "was not positive"
    never.ca_speed = 500.0;
    CHECK(derive_reason(never) == "energy");

    ReasonInput receding = never;
    receding.best_closing = -10.0;  // the range rose: never closed
    CHECK(derive_reason(receding) == "energy");

    // Too slow at the closest approach (under kTooSlow): energy.
    ReasonInput slow = closed_fast_miss(er::kNone);
    slow.best_closing = 50.0;
    slow.ca_speed = kTooSlow - 0.001;
    CHECK(derive_reason(slow) == "energy");

    // Exactly kTooSlow is NOT "too slow" (the rule is strictly under): the
    // end-based reasons decide. With a ground end, that is "ground".
    ReasonInput exact = closed_fast_miss(er::kGround);
    exact.ground_impact = true;
    exact.best_closing = 50.0;
    exact.ca_speed = kTooSlow;  // exactly at the threshold: not energy
    CHECK(derive_reason(exact) == "ground");

    // Closing and fast enough: not energy; the end decides ("unfinished" for
    // a round still flying).
    ReasonInput fine = closed_fast_miss(er::kNone);
    CHECK(derive_reason(fine) == "unfinished");
}

VIPER_TEST("reason: ground, timeout, fuze and unfinished ends") {
    // The end-based reasons, with the energy heuristic out of the way.
    CHECK(derive_reason(closed_fast_miss(er::kGround)) == "ground");
    CHECK(derive_reason(closed_fast_miss(er::kTimeout)) == "timeout");
    CHECK(derive_reason(closed_fast_miss(er::kFuzed)) == "fuze");
    CHECK(derive_reason(closed_fast_miss(er::kNone)) == "unfinished");

    // A GroundImpact event makes it ground even when the end is kFuzed (the
    // fuze owns the airburst; the ground event says it hit the ground).
    ReasonInput impact = closed_fast_miss(er::kFuzed);
    impact.ground_impact = true;
    CHECK(derive_reason(impact) == "ground");

    // The energy heuristic comes before the ground reason: a round that never
    // closed and hit the ground is energy, not ground (P1's ordering, kept).
    ReasonInput energy_ground = closed_fast_miss(er::kGround);
    energy_ground.ground_impact = true;
    energy_ground.best_closing = 0.0;  // never closed
    energy_ground.ca_speed = 0.0;
    CHECK(derive_reason(energy_ground) == "energy");
}

VIPER_TEST("reason: the ordering is the documented one, and pure") {
    // The full precedence, pinned end to end: none > slow > the raw ends
    // (with the debug component's refinement) > overload > energy > ground >
    // timeout > fuze > unfinished. Each row puts two reasons in conflict and
    // names the winner the engine documents.
    struct Row {
        const char* what;
        ReasonInput in;
        const char* want;
    };
    const Row rows[] = {
        // A hit beats everything: none, not overload/fov.
        {"hit beats overload",
         [] {
             ReasonInput in;
             in.outcome_hit = true;
             in.debug.present = true;
             in.debug.saturated_g_ticks = 999'999;
             in.debug.lock_loss_cause = lc::kFov;
             return in;
         }(),
         "none"},
        // slow beats overload and energy.
        {"slow beats overload",
         [] {
             ReasonInput in = closed_fast_miss(er::kSlow);
             in.best_closing = 0.0;
             in.ca_speed = 0.0;
             in.debug.present = true;
             in.debug.saturated_g_ticks = 999'999;
             return in;
         }(),
         "slow"},
        // The lost-target refinement beats overload (the raw ends come first).
        {"fov refinement beats overload",
         [] {
             ReasonInput in = closed_fast_miss(er::kLostTarget);
             in.best_closing = 0.0;
             in.debug.present = true;
             in.debug.saturated_g_ticks = 999'999;
             in.debug.lock_loss_cause = lc::kFov;
             return in;
         }(),
         "fov"},
        // The raw lost-target end (no component) beats overload.
        {"lost_target beats overload",
         [] {
             ReasonInput in = closed_fast_miss(er::kLostTarget);
             in.best_closing = 0.0;
             in.debug.present = false;
             in.debug.saturated_g_ticks = 999'999;
             return in;
         }(),
         "lost_target"},
        // Overload beats energy (the counters are the sharper diagnosis).
        {"overload beats energy",
         [] {
             ReasonInput in = closed_fast_miss(er::kNone);
             in.best_closing = 0.0;
             in.debug.present = true;
             in.debug.saturated_g_ticks = 999'999;
             return in;
         }(),
         "overload"},
        // Overload beats the ground end.
        {"overload beats ground",
         [] {
             ReasonInput in = closed_fast_miss(er::kGround);
             in.ground_impact = true;
             in.debug.present = true;
             in.debug.saturated_g_ticks = 999'999;
             return in;
         }(),
         "overload"},
    };
    for (const Row& row : rows) {
        CHECK(derive_reason(row.in) == row.want);
    }

    // Purity: the derivation is a pure function of its input — the same input
    // gives the same reason (no hidden state, no RNG, no wall clock: DR-02).
    ReasonInput in = closed_fast_miss(er::kLostTarget);
    in.debug.present = true;
    in.debug.lock_loss_cause = lc::kMasked;
    in.debug.saturated_g_ticks = 123;
    const std::string first = derive_reason(in);
    for (int i = 0; i < 8; ++i) {
        CHECK(derive_reason(in) == first);
    }
    CHECK(first == "masked");
}