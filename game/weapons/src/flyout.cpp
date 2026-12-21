// The fly-out predictor (W07). See flyout.hpp for the contract: step_body is
// the one integrator, the guidance commands are the W09 laws on true geometry
// (never re-implemented here), the g-limit ramp follows the definition's
// timing exactly as weapons.dynamics feeds it, and the flight ends where the
// live dynamics would end it — ground, flight-time limit or too slow after
// burnout — in the plan's order.
#include "weapons_internal.hpp"

#include <viper/core/dmath.hpp>
#include <viper/fm/atmosphere.hpp>
#include <viper/weapons/body.hpp>
#include <viper/weapons/flyout.hpp>
#include <viper/weapons/fuze.hpp>
#include <viper/weapons/guidance.hpp>
#include <viper/world/environment.hpp>

#include <cmath>
#include <limits>

namespace viper::weapons {
namespace {

// Floors for the divisions (the same convention as guidance.cpp): far below
// any physical value, so they only bite on a degenerate state (a round on top
// of its target, a turn about no axis), where the output is meaningless
// anyway and must merely stay finite. The velocity floor kMinSpeed is the
// shared one from weapons_internal.hpp.
constexpr double kMinRange = 1e-9;  // m, for the range divisions
constexpr double kMinAxis = 1e-9;   // norm, for the turn-axis direction

// launch_zone's search. A fixed iteration count so the cost and the answer are
// deterministic (DR-02): three boundaries, kZoneIterations fly_outs each. The
// reaches boundaries (r_max, r_no_escape) are bisected along the LOS over
// [kReachBracketLo, kReachBracketHi]; the floor sits clear of the launch
// transient the reaches clauses bind on — the fuze arming run and the g and
// speed build-up a rail launch needs — and the ceiling is past any range the
// shipped weapons reach. The arming boundary (r_min) is bisected over a bracket
// that begins inside every fuze's arming distance, so its floor side is always
// unarmed.
constexpr int kZoneIterations = 12;
constexpr double kReachBracketLo = 1.0e3;  // m
constexpr double kReachBracketHi = 1.0e5;  // m
constexpr double kArmBracketLo = 1.0e1;    // m
constexpr double kArmBracketHi = 2.0e4;    // m
// How long the r_no_escape target turns away before it runs straight (s).
constexpr double kNoEscapeTurnTime = 5.0;  // s

// launch_velocity (the launch-kind eject kick) is shared with spawn_munition
// via weapons_internal.hpp — the predictor starts from the state the live
// spawn produces, so the reproduction tests compare the same flight.

// The ideal track: the true geometry as a MunitionSeeker, the perfect-lock
// form of what a seeker would write (the predictor has no seeker: no
// acquisition lag, no zero-order hold, no noise). The laws guard the
// degenerate los themselves; an empty track (zero los) steers on nothing,
// which is the honest answer at zero range.
MunitionSeeker ideal_track(const sim::Vec3& rel, const sim::Vec3& munition_velocity,
                           const sim::Vec3& target_velocity) noexcept {
    MunitionSeeker track{};
    const double range = sim::norm(rel);
    if (range < kMinRange) {
        return track;
    }
    const sim::Vec3 los = rel * (1.0 / range);
    const sim::Vec3 v_rel = target_velocity - munition_velocity;
    // The unit los rotates with the relative velocity's perpendicular part:
    // dlos/dt = v_rel_perp / range, and for a unit vector
    // los_rate = los x dlos/dt (the truth seeker's formula, W09).
    track.los = los;
    track.los_rate = sim::cross(los, v_rel) * (1.0 / range);
    track.range = range;
    track.closing = -sim::dot(v_rel, los);
    return track;
}

// Advances the target one step. The manoeuvre is a ROTATION of the velocity
// vector (owner ruling, W07 P1 review W2): the turn rotates the velocity
// about turn_axis at the rate turn_g * g0 / speed — Rodrigues' formula, the
// trig in core::dm (DR-02). A rotation preserves the speed exactly, so the
// target's energy cannot depend on dt: the semi-implicit Euler turn this
// replaces grew it by (a*dt/v)^2/2 per step (a 9 g turn at 250 m/s gained
// ~8 % over 60 s at dt = 0.02, 8x less at 0.0025), so the target's course —
// and the predicted miss — was a function of the step. The turn ends at
// turn_until seconds of flight (0: the target turns for the whole flight),
// so "turns away then runs" (the plan's r_no_escape target) is one field;
// the last turning step rotates by the time remaining to turn_until rather
// than the full step, so the turn's total rotation is dt-independent
// (review N2, below).
// The turn rate is evaluated at the step's start speed. The constant
// acceleration is added separately, semi-implicit like step_body (velocity
// first, then position with the new velocity); the position then runs
// a*dt^2/2 ahead of the exact integral per step — the header no longer
// claims exactness for it. At rest or with a degenerate axis the turn
// direction is undefined and there is no turn term — the same convention as
// step_body's thrust at zero airspeed.
void step_target(FlyoutTarget& t, double dt, double age) noexcept {
    sim::Vec3 v = t.velocity;
    const bool turning = t.turn_g != 0.0 && (t.turn_until <= 0.0 || age < t.turn_until);
    if (turning) {
        const double speed = sim::norm(v);
        const double axis = sim::norm(t.turn_axis);
        if (speed > kMinSpeed && axis > kMinAxis) {
            // Rotate about the unit axis k at omega = turn_g * g0 / speed:
            // v' = v*cos(theta) + (k x v)*sin(theta) + k*(k . v)*(1 - cos),
            // theta = omega * window, the same direction the Euler turn term
            // had (d v/dt = omega*k x v). The speed is preserved exactly: a
            // rotation, not a force. The window is dt — except on the last
            // turning step, where it is the time remaining to turn_until, so
            // the total rotation over the turn is omega * turn_until
            // regardless of dt (review N2): rotating the full dt on every
            // step ran the turn one step long at a coarse dt (turn_until 5.0
            // is 251 steps / 5.02 s at dt = 0.02 against exactly 5.0 s at
            // 0.0025 — ~35 m of target position after a 20 s run-out at 9 g),
            // the same kind of dt-dependence the rotation model replaced. The
            // turning guard above already ensures age < turn_until, so
            // remaining > 0; both are pure comparisons (DR-02), not std::min.
            const sim::Vec3 k = t.turn_axis * (1.0 / axis);
            const double remaining = t.turn_until <= 0.0 ? dt : t.turn_until - age;
            const double window = dt < remaining ? dt : remaining;
            const double theta = (t.turn_g * fm::kG0 / speed) * window;
            const double c = core::dm::cos(theta);
            const double s = core::dm::sin(theta);
            const sim::Vec3 kv = k * sim::dot(k, v);
            v = v * c + sim::cross(k, v) * s + kv * (1.0 - c);
        }
    }
    t.velocity = v + t.accel * dt;
    t.ecef = t.ecef + t.velocity * dt;
}

}  // namespace

FlyoutResult fly_out(const WeaponDefinition& def, const world::Environment& env,
                     const LaunchState& launch, const FlyoutTarget& target, double dt,
                     int max_steps) {
    FlyoutResult out{};
    // A non-positive step or step count cannot advance a flight: report the
    // launch point and nothing else, deterministically (no step runs, so no
    // flight state exists to report).
    if (!(dt > 0.0) || max_steps <= 0) {
        out.impact_ecef = launch.ecef;
        out.miss = std::numeric_limits<double>::quiet_NaN();
        out.closing = std::numeric_limits<double>::quiet_NaN();
        return out;
    }

    // The round starts from the state spawn_munition would produce.
    PointMass s;
    s.ecef = launch.ecef;
    s.velocity = launch_velocity(def, launch);
    s.mass = def.airframe.mass_launch;

    const GuidanceKind kind = def.guidance.kind;
    const bool guided = kind != GuidanceKind::None;
    // FixedPoint's aim point: the target's position at launch, held fixed for
    // the whole flight (the coordinate a designator would have set at
    // release). Captured before the target moves.
    const sim::Vec3 aim_point = target.ecef;
    FlyoutTarget t = target;  // the target flies its course alongside the round

    // MidcourseThenProNav's handover (owner ruling W1): the live law switches
    // to terminal ProNav as soon as the seeker tracks — the missile's real
    // two-phase flight is a datalink loft, then terminal homing. The
    // predictor has no seeker to model, so it idealises acquisition at a
    // fixed range: the loft gate, the first entry of the loft table whose
    // climb is positive. The gate is an IDEALISED ACQUISITION RANGE — a
    // deterministic criterion for when the predictor switches from the loft
    // phase to terminal homing — not a claim that the loft profile has ended
    // there: the table interpolates, so just inside the gate the live
    // midcourse law still asks for a nonzero climb (the law's own loft term
    // is active above the table's first break point, 0 m in the shipped
    // tables), and the predictor simply stops modelling that phase, flying
    // ProNav on the true geometry from the gate in. The shipped tables start
    // at (0, 0) — a climb of zero at the first entry — so the literal first
    // entry (0 m) would never fire a handover; the first POSITIVE entry is
    // the non-degenerate reading of the same gate (for a table whose first
    // entry already climbs, e.g. (0, 0.05), the gate sits at 0 m — range > 0
    // always — and the round flies the midcourse law to the end; a table
    // with no positive climb has no gate at all and the round flies ProNav
    // from unlock — the "direct" reading). W09 scenario 4's live flight
    // acquires at 2500 m against a 4000 m target — the same shape: loft
    // first, terminal homing inside. The handover compares the range to the
    // TARGET (the true geometry the seeker would see), not the range to the
    // law's intercept point.
    bool midcourse_lofts = false;
    double midcourse_onset = 0.0;
    // The handover latches (review N1, owner ruling): once the predictor has
    // handed over to terminal ProNav it stays handed over — ProNav for the
    // rest of the flight even if the range to the target re-opens across the
    // gate (a tail chase, or a round losing the race at the end — exactly
    // where P2's r_max / r_no_escape sit — would otherwise flip the law back
    // to midcourse+loft and let the flight alternate laws around the gate,
    // a discontinuity in the function P2 bisects on). An acquired seeker does
    // not hand back because the range grew.
    bool handed_over = false;
    if (kind == GuidanceKind::MidcourseThenProNav && !def.guidance.loft.x.empty() &&
        !def.guidance.loft.y.empty()) {
        for (std::size_t i = 0; i < def.guidance.loft.x.size() && i < def.guidance.loft.y.size();
             ++i) {
            if (def.guidance.loft.y[i] > 0.0) {
                midcourse_lofts = true;
                midcourse_onset = def.guidance.loft.x[i];
                break;
            }
        }
    }

    // The closest approach, tracked from the launch geometry: a round that
    // never gets closer than it started is closest at launch (the launch
    // record: time 0, speed/mach/g zero as PointMass starts, closing from
    // the launch geometry). GuidanceKind::None ignores the target entirely;
    // its target fields stay NaN (not applicable, never a measurement).
    if (guided) {
        out.miss = sim::norm(t.ecef - s.ecef);
        const sim::Vec3 rel0 = t.ecef - s.ecef;
        const double r0 = sim::norm(rel0);
        if (r0 >= kMinRange) {
            out.closing = -sim::dot(t.velocity - s.velocity, rel0 * (1.0 / r0));
        }
    }

    // The position before the last step and how the flight ended: a flight
    // that ended on ground contact reports the interpolated surface crossing
    // (owner ruling W3), which needs the sample before the ending one. A
    // flight that timed out, went slow or ran out of steps has no crossing to
    // interpolate: its end state stands. `end` is the end reason the result
    // reports (review S5): the dynamics' three ends, or kSteps when the loop
    // ran out of steps before any of them (the flight was cut short).
    sim::Vec3 prev_ecef = s.ecef;
    std::uint8_t end = end_reason::kSteps;
    // The ground-crossing fraction along the final step's segment (reviews
    // W3/N4/N6), set on the step that ends the flight on ground contact: the
    // linear interpolation of the height estimate between the last two
    // samples. NaN when there is no crossing between them (a flight that
    // started or sat below the surface): the end state stands, the closest
    // approach is not clipped and the time of fall is the end-state age.
    double crossing_frac = std::numeric_limits<double>::quiet_NaN();

    for (int step = 0; step < max_steps; ++step) {
        const sim::Vec3 down = env.down(s.ecef);
        prev_ecef = s.ecef;

        // The ideal command for this step: the weapon's own law on the true
        // geometry, gated by the unlock exactly as the live phase machine
        // gates it (zero command before unlock_time — the guidance authority
        // has not unlocked; the round flies straight off the rail). Zero for
        // GuidanceKind::None (the switch's None case is unreachable: guided
        // is false there).
        sim::Vec3 cmd{};
        if (guided && s.age >= def.guidance.unlock_time) {
            const sim::Vec3 rel = t.ecef - s.ecef;
            switch (kind) {
                case GuidanceKind::ProNav:
                    cmd = pronav_accel(def.guidance, ideal_track(rel, s.velocity, t.velocity),
                                       s.velocity, down);
                    break;
                case GuidanceKind::LaserHome:
                    // The spot is the target (the designator marks it);
                    // full_command is the ramped lift limit of the last step,
                    // as GuidanceSystem::step feeds it.
                    cmd = laser_home_accel(def.guidance, ideal_track(rel, s.velocity, t.velocity),
                                           s.velocity, down, s.g_available * fm::kG0);
                    break;
                case GuidanceKind::MidcourseThenProNav:
                    // Owner ruling W1: the datalink loft phase, then the
                    // handover to terminal ProNav at the loft gate (above —
                    // the comment at the onset computation). The midcourse
                    // phase is the live midcourse law itself, fed the true
                    // target state where the live law reads the datalinked
                    // estimate: the perfect-datalink limit (support
                    // continuous, zero inertial drift, the straight
                    // extrapolation exact). The loft term is the law's own —
                    // never re-implemented here. The terminal phase is the
                    // same ProNav on the true geometry the ProNav kind flies:
                    // without the handover the predictor would chase a stale
                    // intercept point (the constant-velocity extrapolation of
                    // a manoeuvring target) instead of the true los rate —
                    // exactly the r_no_escape case P2 bisects on. The
                    // handover latches (review N1, owner ruling — why: the
                    // declaration above): the first step at or below the gate
                    // hands over and sets handed_over; from then on ProNav for
                    // the rest of the flight even if the range re-opens across
                    // the gate, so the flight does not alternate laws around
                    // the gate. Degenerate readings (above): no positive climb
                    // → ProNav from unlock, the latch moot; first entry
                    // already positive → onset 0, range > 0 always, midcourse
                    // to the end, the latch never trips.
                    if (!handed_over && midcourse_lofts && sim::norm(rel) > midcourse_onset) {
                        cmd = midcourse_accel(def.guidance, t.ecef, t.velocity, s.ecef, s.velocity,
                                              down);
                    } else {
                        handed_over = true;
                        cmd = pronav_accel(def.guidance, ideal_track(rel, s.velocity, t.velocity),
                                           s.velocity, down);
                    }
                    break;
                case GuidanceKind::FixedPoint:
                    // ProNav on the stationary aim point: the target's launch
                    // position, held fixed (the designator's coordinate).
                    cmd = fixed_point_accel(def.guidance, aim_point, s.ecef, s.velocity, down);
                    break;
                case GuidanceKind::None: break;
            }
        }

        StepInput in;
        in.def = &def;
        in.air = env.air(s.ecef);
        in.wind = env.wind_ecef(s.ecef);
        in.down = down;
        in.accel_command = cmd;
        // The g-limit ramp (body.hpp, StepInput::g_ramp): the exact call
        // weapons.dynamics makes (munition_system.cpp), from the definition's
        // unlock/ramp timing. Without it the predicted fly-out diverges from
        // the live sim over the first unlock_time + g_ramp_time seconds,
        // while the limit is still ramping. The command itself is never
        // scaled; the ramp scales the lift limit inside step_body. Unguided
        // rounds have no guidance component live and keep the default 1.0.
        if (guided) {
            in.g_ramp = g_ramp_factor(s.age, def.guidance.unlock_time, def.guidance.g_ramp_time);
        }

        // The end conditions see the phase on entry, as MunitionSystem::step
        // does: coasting means the motor has burnt out — age past burn_time
        // is exactly when the live phase turns from Boost to Coast.
        const bool coasting_on_entry = s.age >= def.motor.burn_time;
        // The relative position before the step: the closest approach is the
        // segment minimum over the step (below), and the segment needs both
        // ends. The age on entry is the step's time base.
        const sim::Vec3 rel_before = guided ? t.ecef - s.ecef : sim::Vec3{};
        const double age_on_entry = s.age;
        step_body(s, in, dt);
        if (guided) {
            // The turn ends at the first step that starts at or after
            // turn_until (the age on entry is the flight time of the step).
            step_target(t, dt, age_on_entry);
        }

        // The end, in the plan's order — the same three conditions
        // MunitionSystem::step applies, so the predictor stops where the live
        // round would have died (the ground, the flight-time limit, then too
        // slow after burnout). A flight that reaches none of them ran out of
        // steps: `end` stays kSteps (review S5). The ground test is read here
        // (before the closest-approach record below) because a ground-ending
        // step clips its segment at the crossing (review N4); the phase the
        // ground test needs (coasting_on_entry) is read on step entry above.
        // The end-state height is read once: it decides the ground end and
        // feeds the crossing fraction below.
        const double h_end = env.height_above_ground(s.ecef);
        const bool below = h_end < 0.0;
        if (below) {
            // The crossing fraction along this step's segment: the same
            // linear interpolation the impact point uses (owner ruling W3).
            // h0 < 0: the flight started (or sat) below the surface — there
            // is no crossing between the last two samples and the end state
            // stands (crossing_frac stays NaN).
            const double h0 = env.height_above_ground(prev_ecef);
            if (h0 >= 0.0) {
                // The denominator is strictly positive (h0 >= 0 > h_end); the
                // floor is the convention, and it only bites on a degenerate
                // pair.
                const double denom = h0 - h_end;
                crossing_frac = denom > 0.0 ? h0 / denom : 0.0;
            }
        }

        // The closest approach: the per-step SEGMENT minimum, not the sample
        // at the step end. A converged pursuit passes through the target
        // within a step, so a step-end sample lands anywhere in
        // [0, v_rel*dt/2] of it — larger than the fuze trigger radius for the
        // shipped weapons at the predictor's own default dt (the W07 P1
        // review C1): a direct hit would report reaches == false on step
        // phase alone. closest_approach (fuze.hpp) is the live fuze's own
        // within-tick geometry — pure arithmetic on the two relative
        // positions, so the W05 boundary is untouched and the predictor sees
        // the same pass the fuze would trigger on. The record is taken at the
        // segment minimum: the time at the minimum (the step's age base plus
        // the fraction into it), speed/mach/g_available as of the step's
        // start (body.hpp's convention), and the closing as the range rate at
        // the closest point — ~0 at a true minimum (the relative segment is
        // perpendicular to the relative velocity there), and the honest
        // closing/opening rate when the minimum lies at a segment end.
        //
        // Review N4: on a step that ends on ground contact the segment is
        // CLIPPED at the crossing — the round is dead below the surface, and
        // a minimum taken over the sub-ground part could be up to a step's
        // travel better than the geometry the round achieved before impact
        // (for a target on or near the ground, the recorded miss could
        // under-report by that much). Air-target flights never end on the
        // ground and are unchanged; a flight with no crossing to interpolate
        // (it started below the surface) keeps the whole segment, as the
        // impact point does. The clip scales the recorded time with the
        // segment: ca.t is a fraction of the segment handed to
        // closest_approach, so on a clipped step the recorded time is the
        // age base plus ca.t * crossing_frac * dt — the time at the crossing
        // when the minimum lies at the clipped end, not the end-state age.
        if (guided) {
            sim::Vec3 rel_after = t.ecef - s.ecef;
            double clip = 1.0;
            if (below && !std::isnan(crossing_frac)) {
                rel_after = rel_before + (rel_after - rel_before) * crossing_frac;
                clip = crossing_frac;
            }
            const Approach ca = closest_approach(rel_before, rel_after);
            if (ca.distance < out.miss) {
                out.miss = ca.distance;
                out.time = age_on_entry + ca.t * clip * dt;
                out.speed = s.speed;
                out.mach = s.mach;
                out.g_available = s.g_available;
                const sim::Vec3 rel_min = rel_before + (rel_after - rel_before) * ca.t;
                const double r_min = sim::norm(rel_min);
                out.closing = r_min >= kMinRange
                                  ? -sim::dot(t.velocity - s.velocity, rel_min * (1.0 / r_min))
                                  : 0.0;  // on top of the target: the range rate is undefined
            }
        }

        if (below) {
            end = end_reason::kGround;
            break;
        }
        if (s.age > def.limits.max_flight_time) {
            end = end_reason::kTimeout;
            break;
        }
        if (coasting_on_entry && s.speed < def.limits.min_speed) {
            end = end_reason::kSlow;
            break;
        }
    }

    out.end = end;

    out.impact_ecef = s.ecef;
    // A flight that ended on ground contact reports the INTERPOLATED surface
    // crossing, not the end state: the end state is below the surface by up
    // to one step's travel (the round arrives at 250-330 m/s: up to ~6.5 m
    // at the 0.02 s cue step), and a cue that read it would carry a mean
    // ~3 m long bias at that step (owner ruling W3, review W3). Linear
    // between the last two samples straddling height zero — the same
    // crossing the live fuze interpolates for an armed round's ground burst
    // (munition_system.cpp defers the ground to the fuze, which walks the
    // segment back to the surface). Airborne terminations (timeout, slow,
    // steps) keep the end state: there is no crossing to interpolate.
    if (end == end_reason::kGround) {
        // The crossing fraction was computed on the ending step (above), the
        // same linear interpolation the closest-approach clip uses (review
        // N4); NaN there means no crossing between the last two samples (the
        // flight started or sat below the surface) and the end state stands.
        if (!std::isnan(crossing_frac)) {
            out.impact_ecef = prev_ecef + (s.ecef - prev_ecef) * crossing_frac;
        }
    }
    if (guided) {
        // reaches — the plan's full definition: closest approach within the
        // fuze trigger radius AND the speed at it at least min_speed AND the
        // g at it at least min_g_available. The g clause is the W07 P2a
        // addition: the min_g_available column now exists, so all three
        // thresholds are weapon.csv columns and all three clauses are live.
        // test_missile ships min_g_available = 0, keeping the speed clause the
        // binding constraint the P1 tests assert.
        out.reaches = out.miss <= def.fuze.trigger_radius && out.speed >= def.limits.min_speed &&
                      out.g_available >= def.limits.min_g_available;
    } else {
        // None: no engagement, no closest approach. The target fields are
        // not applicable; the flight state is the end state — except the
        // time, which is the interpolated crossing's time (review N6): the
        // impact point is the crossing (owner ruling W3), so the time of
        // fall W14's release cue reads must be the time AT the crossing, not
        // the end-state age (late by up to one step: the end state is below
        // the surface by up to a step's travel). The crossing sits at
        // crossing_frac into the final step, whose age runs from s.age - dt
        // to s.age. speed/mach/g_available stay the end-state values (the
        // step-start convention of the guided record would need the pre-step
        // state; the cue reads the time, and one step of speed at the cue
        // step is below the cue's own resolution). A flight with no crossing
        // (no ground end, or started below the surface) keeps the end-state
        // age, consistent with its end-state impact point.
        out.reaches = false;
        out.miss = std::numeric_limits<double>::quiet_NaN();
        out.closing = std::numeric_limits<double>::quiet_NaN();
        out.time = std::isnan(crossing_frac) ? s.age : s.age - (1.0 - crossing_frac) * dt;
        out.speed = s.speed;
        out.mach = s.mach;
        out.g_available = s.g_available;
    }
    return out;
}

sim::Vec3 impact_point(const WeaponDefinition& def, const world::Environment& env,
                       const LaunchState& launch) {
    // fly_out with no target: the default FlyoutTarget. For GuidanceKind::
    // None — the unguided case W14's release cue reads — the target is
    // ignored and this is the ground crossing.
    //
    // A guided definition gets NaN, not a point (review S4, axis G): its
    // impact point needs its target, and flying at the default target (the
    // ECEF origin, below the surface everywhere) would steer the round into
    // the ground a plausible-looking distance downrange — a plausible but
    // meaningless answer for a round that would really fly at a designee.
    // NaN is loud; use fly_out with the real target for a guided round.
    if (def.guidance.kind != GuidanceKind::None) {
        return {std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::quiet_NaN(),
                std::numeric_limits<double>::quiet_NaN()};
    }
    return fly_out(def, env, launch, FlyoutTarget{}).impact_ecef;
}

LaunchZone launch_zone(const WeaponDefinition& def, const world::Environment& env,
                       const world::Kinematics& shooter, const world::Kinematics& target) {
    // The line of sight from shooter to target — the direction the three
    // boundaries are measured along. A target on top of the shooter has no line
    // of sight; fall back to the shooter's velocity direction (or +X at rest) so
    // the search still runs on a defined axis.
    const sim::Vec3 to_target = target.ecef - shooter.ecef;
    const double r0 = sim::norm(to_target);
    sim::Vec3 los;
    if (r0 >= kMinRange) {
        los = to_target * (1.0 / r0);
    } else {
        const double speed = sim::norm(shooter.velocity);
        los = speed >= kMinRange ? shooter.velocity * (1.0 / speed) : sim::Vec3{1.0, 0.0, 0.0};
    }

    // The launch state is the shooter's own; fly_out adds the launch kind's
    // eject kick through launch_velocity exactly as a live release does. The
    // SimId bookkeeping fields are not read by the predictor.
    LaunchState launch{};
    launch.ecef = shooter.ecef;
    launch.velocity = shooter.velocity;
    launch.attitude = shooter.attitude;

    // The escape axis for r_no_escape: the target's velocity crossed with the
    // line of sight. The turn model rotates the velocity toward turn_axis x
    // velocity, and (velocity x LOS) x velocity points along the LOS component
    // of the velocity perpendicular to it, so a positive turn_g about this axis
    // turns the target straight away from the shooter — the course that opens
    // the most range. A target already flying along the LOS has no axis and so
    // does not turn.
    const sim::Vec3 escape_axis = sim::cross(target.velocity, los);

    // The target at a candidate range r along the LOS: the same point on the
    // LOS, the target's own velocity, and — for the evading case — the escape
    // turn for kNoEscapeTurnTime before it runs straight.
    const auto target_at = [&](double r, bool evading) {
        FlyoutTarget t;
        t.ecef = shooter.ecef + los * r;
        t.velocity = target.velocity;
        if (evading) {
            t.turn_g = def.limits.no_escape_g;
            t.turn_axis = escape_axis;
            t.turn_until = kNoEscapeTurnTime;
        }
        return t;
    };

    // Bisect a predicate that is true below the boundary and false above it:
    // kZoneIterations halvings of [lo, hi], one fly_out per halving. The
    // bisection only finds a boundary when the bracket straddles it (true at
    // lo, false at hi). A bracket that does not straddle — the predicate false
    // at the floor, as for a round too weak to reach, or true at the ceiling,
    // as for one that reaches past it — holds no boundary inside it, and
    // bisecting anyway converges to a bracket edge that is not one. Probe the
    // endpoints first and report NaN ("no boundary within the search range")
    // rather than a fabricated edge. The two endpoint probes are fixed fly_outs
    // like the halvings, so the zone stays a deterministic function of its
    // inputs (DR-02). The shipped weapons' brackets straddle, so this changes
    // nothing for them; it only makes the degenerate case honest.
    const auto bisect = [](double lo, double hi, const auto& holds) -> double {
        if (!holds(lo) || holds(hi)) {
            return std::numeric_limits<double>::quiet_NaN();
        }
        for (int i = 0; i < kZoneIterations; ++i) {
            const double mid = 0.5 * (lo + hi);
            if (holds(mid)) {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        return 0.5 * (lo + hi);
    };

    // r_max: the greatest range at which the round reaches the straight target.
    const double r_max = bisect(kReachBracketLo, kReachBracketHi, [&](double r) {
        return fly_out(def, env, launch, target_at(r, false)).reaches;
    });

    // r_no_escape: the same against the target that turns away and runs.
    const double r_no_escape = bisect(kReachBracketLo, kReachBracketHi, [&](double r) {
        return fly_out(def, env, launch, target_at(r, true)).reaches;
    });

    // r_min: the least range at which the fuze is armed at the closest approach.
    // reaches ignores arming (S6), so arming is checked here rather than
    // assumed. The bisected predicate is the complement — not armed — because
    // arming has the opposite polarity to reaches: false below the floor and
    // true above it, so "not armed" holds at the bracket floor and fails at the
    // ceiling, and the same bisection finds the floor. The distance-from-launch
    // term uses the launch range as its proxy — at the closest approach the
    // round is at the target, and the shipped fuze arming distances are far
    // below any range this boundary is searched over, so the time term binds.
    const double r_min = bisect(kArmBracketLo, kArmBracketHi, [&](double r) {
        const FlyoutResult out = fly_out(def, env, launch, target_at(r, false));
        return !fuze_arms(def.fuze, out.time, r);
    });

    LaunchZone zone;
    zone.r_min = r_min;
    zone.r_no_escape = r_no_escape;
    zone.r_max = r_max;
    return zone;
}

}  // namespace viper::weapons
