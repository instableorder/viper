// The fly-out predictor (docs/plans/W07-flyout-and-launch-zone.md).
//
// fly_out answers "if I shot now, would it get there, and with what left?" by
// flying the weapon's own dynamics — step_body, the one integrator (body.hpp),
// so the predictor and the live sim cannot disagree — against a target that
// flies a straight course (optionally a constant-g turn plus a constant
// acceleration), under IDEAL guidance: the weapon's own law (W09) on true
// geometry, with the real autopilot lag and limits. No seeker, no noise, no
// datalink lag: the predictor is the ideal-seeker limit of the live system,
// which is what a launch cue (W15 sites, W14 release, scenario envelopes)
// needs. A tuning change in the dynamics or a law moves the cue and the real
// missile together.
//
// Three things bind the predictor to the live stack:
//   * the integration is step_body and nothing else. The predictor never
//     re-implements dynamics and never re-derives alpha or the limits: the
//     commanded lateral acceleration goes into StepInput::accel_command and
//     step_body splits it between lift and thrust in the proportion of their
//     limits and clamps it to the ramped limit (W05 step 5 — "W07 and W09
//     must use the same formula");
//   * a guided round's g-limit ramp is set from g_ramp_factor (guidance.hpp)
//     with the definition's unlock/ramp timing — the exact call
//     weapons.dynamics makes (munition_system.cpp). Without it the predicted
//     fly-out diverges from the live sim over the first unlock_time +
//     g_ramp_time seconds, while the limit is still ramping (body.hpp,
//     StepInput::g_ramp). The command itself is never scaled; the ramp scales
//     the lift limit inside step_body;
//   * the launch velocity follows spawn_munition's rule (the launch kind adds
//     eject_speed along the body axes), so the predictor starts from the same
//     state the live spawn produces and the reproduction tests compare the
//     same flight.
//
// The guidance kinds. The plan's fly_out covers None, ProNav and
// MidcourseThenProNav; the other two kinds map onto the same W09 laws rather
// than being left unmapped (an unmapped kind must not return a plausible-
// looking wrong result):
//   * None: no guidance — the round integrates to the ground and
//     impact_ecef is filled (this is impact_point). The target is ignored:
//     no closest approach, no reaches; the target fields of FlyoutResult are
//     NaN, which is "not applicable", never a measurement;
//   * ProNav: pronav_accel on the true geometry every step — the ideal track
//     (perfect lock from launch; the live seeker's acquisition lag and the
//     100 Hz zero-order hold are not modelled);
//   * MidcourseThenProNav: the live midcourse law itself (midcourse_accel),
//     fed the true target state where the live law reads the datalinked
//     estimate — the perfect-datalink limit of the live law: support
//     continuous (the extrapolation between updates is exact for the straight
//     part of a course), zero inertial drift — flying the definition's loft
//     profile, THEN handing over to terminal ProNav on the true geometry
//     (owner ruling W1; the missile's real two-phase flight is a datalink
//     loft, then terminal homing). The live law switches to ProNav as soon
//     as the seeker tracks; the predictor has no seeker to model, so it
//     idealises acquisition at a fixed range — the loft gate, the first
//     entry of the loft table whose climb is positive. The gate is an
//     idealised acquisition range: a deterministic criterion for when the
//     predictor switches from the loft phase to terminal homing, not a claim
//     that the loft profile has ended there (the table interpolates — the
//     live law's own loft term is still active just inside the gate; the
//     predictor simply stops modelling that phase). Above the gate the
//     midcourse law flies (the loft term is the law's own, never
//     re-implemented here); at or below it the predictor flies pronav_accel
//     on the true geometry, the same law the ProNav kind flies; the
//     handover LATCHES (review N1): once below the gate the predictor flies
//     ProNav for the rest of the flight even if the range re-opens across
//     the gate — an acquired seeker does not hand back because the range
//     grew, and the flight must not alternate laws around the gate. Without
//     the handover it would chase a stale intercept point against a
//     manoeuvring target instead of the true los rate. A table with no
//     positive climb has no gate: ProNav from unlock (the "direct"
//     reading); a table whose first entry already climbs has its gate at 0 m
//     — range > 0 always — so midcourse to the end.
//   * FixedPoint: fixed_point_accel against a STATIONARY aim point — the
//     target's position at launch, held fixed for the whole flight. The live
//     law flies MunitionGuidance::aim_point (a support-provided fixed
//     coordinate); the predictor has no support to read, so the coordinate a
//     designator would have set at release — the target's position when the
//     shot is taken — is the aim point;
//   * LaserHome: laser_home_accel on the true geometry — the spot is the
//     target (the designator marks it), and full_command is the ramped lift
//     limit (s.g_available * g0), exactly as GuidanceSystem::step feeds it.
// For every guided kind the unlock gate is reproduced: zero command before
// def.guidance.unlock_time, as in the live phase machine (the guidance
// authority has not unlocked yet; the round falls clear or flies straight off
// the rail).
//
// reaches — the plan's full definition: closest approach within the fuze
// trigger_radius AND g_available >= min_g_available AND speed >= min_speed.
// All three thresholds are weapon.csv columns (trigger_radius,
// min_g_available, min_speed), so all three clauses are live. The g clause
// arrived in W07 P2a with the min_g_available column; test_missile ships 0
// so the speed clause stays the binding constraint the P1 tests assert.
//
// The flight ends where the live dynamics would end it, in the plan's order:
// the ground (height above ground below zero), max_flight_time, or below
// min_speed after burnout — or max_steps runs out, whichever comes first. The
// round is integrated at a fixed dt for at most max_steps steps: deterministic
// and bounded. A coarser dt than the live 0.0025 s step is fine for a cue
// (the small-command response differs by about 1 % — W05 P1 review); the tests
// state the tolerances.
//
// Determinism (DR-02): no wall clock, no RNG, no unordered iteration, every
// division floored. Identical inputs give bit-identical outputs. fly_out is
// pure arithmetic on its arguments and the Environment's point queries, so it
// can run inside the sim (the W15 sites call it at 1 Hz in the Tactical
// group) without costing determinism.
#pragma once

#include <viper/sim/vec.hpp>
#include <viper/weapons/definition.hpp>
#include <viper/weapons/munition.hpp>
#include <viper/world/components.hpp>
#include <viper/world/environment.hpp>

#include <cstdint>

namespace viper::weapons {

// The target the predictor measures against: its ECEF state at the time of
// the fly_out call, plus the optional manoeuvre. Constant-rate manoeuvre, may
// be 0:
//   * turn_g: the lateral g of a coordinated turn about turn_axis — the
//     velocity ROTATES about the axis at the rate turn_g * g0 / speed, so the
//     turn pulls turn_g g for an axis perpendicular to the velocity (the
//     plan's r_no_escape target: "turns away at
//     launch with a data-defined g and then runs") and the target's speed is
//     preserved exactly through it: a rotation, not an Euler force, so the
//     target's energy cannot depend on dt (owner ruling, W07 P1 review W2).
//     The rate is about the axis, not about the velocity-perpendicular
//     component: the lateral acceleration is turn_g * g0 * sin(angle between
//     axis and velocity), so the turn pulls the full turn_g g only for a
//     perpendicular axis (review N5 — the model does not normalise by the
//     perpendicular speed; an inclined axis simply turns slower laterally).
//     0 is no turn. A zero turn_axis is also no turn (there is no axis to
//     turn about), as is a target at rest (the turn direction is undefined
//     then). The sign of turn_g chooses the direction about the axis;
//   * turn_axis: the turn axis, ECEF (the direction of the angular velocity;
//     right-hand rule: the velocity turns toward turn_axis x velocity). Not
//     required to be unit;
//   * turn_until: the flight time (s) after which the target stops turning
//     and runs straight — "turns away then runs" in one field. 0 (the
//     default) is no turn end: the target turns for the whole flight (the
//     behaviour before the field existed). A positive value ends the turn at
//     the first step that starts at or after it;
//   * accel: a constant acceleration, m/s^2, ECEF, added to the target's
//     velocity each step (semi-implicit Euler; 0: none). A deliberate widening
//     of the plan, which specified a scalar `double accel` here (review S7): a
//     scalar would need a direction the plan never fixed, while a vector is
//     unambiguous and covers any ECEF direction — the plan's along-track case
//     is one caller-chosen direction of it.
// The target is integrated with the same fixed dt as the round: the turn is
// an exact rotation of the velocity vector (the speed preserved exactly; the
// path a polygon inscribed in the true circle, cutting the arc by a fraction
// of a step's travel), and the constant acceleration is semi-implicit Euler
// like step_body — the position runs a*dt^2/2 ahead of the exact integral
// per step (a*t*dt/2 over a flight of t seconds), so the course is exact for
// the straight part only.
struct FlyoutTarget {
    sim::Vec3 ecef{};
    sim::Vec3 velocity{};
    double turn_g = 0.0;
    sim::Vec3 turn_axis{};
    double turn_until = 0.0;
    sim::Vec3 accel{};
};

// What the predictor answers. For the guided kinds, time, speed, mach,
// g_available and closing are the munition's state AT THE CLOSEST APPROACH —
// the per-step SEGMENT minimum of the relative position (the live fuze's own
// within-tick geometry, closest_approach in fuze.hpp), not the sample at a
// step end: a converged pursuit passes through the target within a step, so
// a step-end sample would land anywhere in [0, v_rel*dt/2] of it — larger
// than the fuze radius for the shipped weapons at the predictor's own default
// dt, and a direct hit would report reaches == false on step phase alone. On
// a step that ends on ground contact the segment is clipped at the surface
// crossing (review N4): the round is dead below the surface, and a minimum
// taken over the sub-ground part could be up to a step's travel better than
// the geometry the round achieved before impact — for a target on or near the
// ground the recorded miss would under-report by that much. The clip uses the
// same interpolated crossing as impact_ecef (owner ruling W3), and scales the
// recorded time with it, so miss, time and impact point stay consistent; air-
// target flights never end on the ground and are unchanged.
// (speed, mach and g_available follow step_body's as-of-step-start
// convention; time is the minimum's time within its step; closing is the
// range rate at the minimum — ~0 at a true one, and 0 when the round is on
// top of the target and the range rate is undefined); miss is the
// closest-approach distance in metres under ideal guidance;
// reaches is the definition above (trigger_radius AND min_speed AND
// min_g_available — all weapon.csv columns). For
// GuidanceKind::None there is no engagement: reaches is false, miss and
// closing are NaN. time is the time of fall — what W14's release cue reads —
// the time AT the ground crossing for a round that ended on ground contact
// (interpolated with the same fraction as impact_ecef, review N6: the
// end-state age would be up to one step late); speed, mach and g_available are
// the state at the END of the flight. impact_ecef is where the predicted flight ENDED: for a round
// that ended on ground contact, the INTERPOLATED surface crossing — linear between the last two
// samples straddling height zero (owner ruling W3): the end state is below the surface by up to one
// step's travel (up to ~6.5 m at the 0.02 s cue step), and a cue that read it would carry a mean ~3
// m long bias at that step; the crossing is the same interpolation the live fuze makes for an armed
// round's ground burst. For a round that timed out, went slow or ran out of steps, the last
// position (no crossing to interpolate); a flight that started below the surface has no crossing
// either — the end state stands.
struct FlyoutResult {
    bool reaches = false;
    double time = 0.0;
    double speed = 0.0;
    double mach = 0.0;
    double g_available = 0.0;
    double closing = 0.0;
    double miss = 0.0;
    sim::Vec3 impact_ecef{};
    // Why the flight ended (review S5): end_reason::kGround / kTimeout / kSlow
    // for the dynamics' three ends; kSteps when the loop ran out of steps
    // before any of them (the flight was cut short — e.g. the default
    // max_steps at a coarse dt stops a 2 km fall at 15 s); kNone for a
    // degenerate input that never advanced a flight. The same vocabulary as
    // MunitionBody::end_reason for the three dynamics ends, so a fly_out end
    // is directly comparable to the live stack's; kSteps is the predictor's.
    std::uint8_t end = end_reason::kNone;
};

// The fly-out predictor. `launch` is the release state (the same LaunchState
// spawn_munition takes: the launch kind's eject kick is added here exactly as
// it is at spawn); `target` the target to measure against (ignored for
// GuidanceKind::None). Fixed dt and fixed step count: deterministic and
// bounded (the defaults suit a cue — 0.02 s for up to 120 s; the live step is
// sim::kTickSeconds). A non-positive dt or step count cannot advance a
// flight: the result reports the launch point and nothing else. See the
// header for the guidance-kind dispatch, the reaches definition and the
// determinism contract.
[[nodiscard]] FlyoutResult fly_out(const WeaponDefinition& def, const world::Environment& env,
                                   const LaunchState& launch, const FlyoutTarget& target,
                                   double dt = 0.02, int max_steps = 6000);

// The impact point of an unguided store: fly_out with no target (a default
// FlyoutTarget). For GuidanceKind::None — the unguided case W14's release cue
// reads — that is the ground crossing, where the round lands. A guided
// definition returns NaN (review S4): a guided round's impact point needs its
// target, and steering at the default target (the ECEF origin, below the
// surface everywhere) would return a plausible but meaningless point; use
// fly_out with the real target for a guided round.
[[nodiscard]] sim::Vec3 impact_point(const WeaponDefinition& def, const world::Environment& env,
                                     const LaunchState& launch);

// The launch zone: the three range boundaries, in metres measured along the
// shooter-to-target line of sight, that bound an effective shot. Each is the
// range at which one of the predictor's own predicates flips, found by the
// bisection launch_zone runs over that range — a fixed iteration count of one
// fly_out each, so the zone is a deterministic function of its inputs (DR-02:
// no early exit, no data-dependent loop bound):
//   * r_max — the greatest launch range at which the round still reaches a
//     target holding course and speed (fly_out's reaches);
//   * r_no_escape — the greatest launch range at which the round still reaches
//     a target that turns away at launch with limits.no_escape_g about the
//     escape axis and then runs; r_no_escape <= r_max, and strictly less
//     whenever the turn alters the target's course. A target already flying
//     along the line of sight has no escape axis (the cross product vanishes)
//     and does not evade, so there the two coincide;
//   * r_min — the least launch range at which the fuze is armed at the closest
//     approach (fuze_arms at the fly-out's time): below it the round arrives
//     ahead of its arming and is a dud.
//
// A boundary is NaN when the bisection's search bracket does not straddle it —
// the predicate never flips inside the bracket (an unguided definition, or one
// too weak to reach, never reaches within the reach bracket; a fuze that is
// already armed at the floor or never arms at the ceiling fails the arming
// bracket). NaN means "no boundary within the search range", not zero and not
// a fabricated bracket edge; a zone carrying a NaN boundary is degenerate and
// bounds no effective shot. The bracket probes that detect this are fixed
// fly_outs, so the zone stays deterministic (DR-02).
//
// Cost (S8, considered and set aside): a fixed 42 fly_outs per call for a
// weapon whose brackets all straddle — three boundaries, each two bracket-
// endpoint probes plus twelve bisection halvings. The fly-outs reach out to the
// far bracket bounds and run long, and they dominate. Stopping a guided flight
// once its closest approach is past would cut those steps, but it would change
// how a guided flight ends — its end reason and its impact point — for every
// guided caller, so fly_out's termination is left alone and the cost is
// documented here instead; the zone stays the deterministic function it is.
struct LaunchZone {
    double r_min = 0.0;        // m, the fuze-arming floor
    double r_no_escape = 0.0;  // m, the evading-target ceiling
    double r_max = 0.0;        // m, the straight-target ceiling
};

// The launch zone for `def` launched from `shooter`'s kinematics at `target`.
// The launch state is the shooter's own — position, velocity, attitude — and
// fly_out applies the launch kind's eject kick through launch_velocity exactly
// as a live release does. This is the weapon's envelope against the target,
// not a prediction for the target's present range: the boundaries are searched
// along the current line of sight, but they do not depend on whether the shot
// at that range would succeed. Meaningful for a guided definition; for an
// unguided one the reaches predicates are never satisfied and the zone
// degenerates (W14's release cue reads impact_point, not this).
[[nodiscard]] LaunchZone launch_zone(const WeaponDefinition& def, const world::Environment& env,
                                     const world::Kinematics& shooter,
                                     const world::Kinematics& target);

}  // namespace viper::weapons
