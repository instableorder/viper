// Munition point-mass dynamics (docs/plans/W05-munition-dynamics.md).
//
// step_body is the one integrator: the live system (weapons.dynamics) and the
// fly-out predictor (W07) both call it, so they cannot disagree. The state is
// a point mass; everything the definition says about fins, motor and
// autopilot enters through the seven steps of the plan, in their given
// order. Only +, -, *, /, std::sqrt and core::dm functions are used (DR-02),
// and every division by speed, qbar or mass is floored, so a degenerate
// state stays finite instead of poisoning the trajectory.
#pragma once

#include <viper/fm/atmosphere.hpp>
#include <viper/sim/vec.hpp>
#include <viper/weapons/definition.hpp>

namespace viper::weapons {

// What step_body advances. speed, mach and qbar are the air-data outputs of
// the last step (through the air mass, not the ground), as of the start of
// that step, before its velocity update (a min_speed end condition sees the
// speed the round had entering its last step). accel_achieved and alpha are
// what the autopilot and the lift produced last.
struct PointMass {
    sim::Vec3 ecef{};
    sim::Vec3 velocity{};
    double mass = 0.0;           // kg, output only: step_body recomputes it from age
    double age = 0.0;            // s since launch
    sim::Vec3 accel_achieved{};  // lateral, ECEF, after lag and limits
    double alpha = 0.0;          // rad, angle of attack implied by the lift
    double speed = 0.0;          // m/s, airspeed
    double mach = 0.0;
    double qbar = 0.0;         // Pa
    double g_available = 0.0;  // lift limit at the last step, in g
};

// Everything one step needs from outside the point mass. `down` is the unit
// gravity direction (ECEF); gravity enters as g0 along it. `accel_command`
// is the lateral, ECEF acceleration guidance asks for; zero when there is no
// guidance (the weapons.guidance system fills it in, W09). `g_ramp` scales
// the airframe's lift limit (W09, owner decision): the guidance authority
// ramps in after the unlock, so the LIMIT — not the command — ramps from 0
// to full. It is a fraction of the full limit and step_body clamps it to
// [0, 1]; 1.0 (the default) is no ramp, so callers that do not set it (the
// W05 tests, weapons_regression, unguided rounds) are unaffected. The W07
// fly-out predictor must NOT read this as optional for a guided round: it
// sets `g_ramp` from g_ramp_factor (the same function weapons.dynamics
// feeds), or its predicted fly-out diverges from the live sim over the
// first unlock + g_ramp_time seconds, when the limit is still ramping.
struct StepInput {
    const WeaponDefinition* def;
    fm::Air air;
    sim::Vec3 wind{};
    sim::Vec3 down{};
    sim::Vec3 accel_command{};
    double g_ramp = 1.0;
};

// Advances the point mass one step of dt seconds, in the plan's order:
// motor, air data, lift limit, autopilot, lift and drag, sum, integrate.
// The achieved acceleration is split into lift and thrust parts in the
// proportion of their limits (see step 5 in body.cpp); W07 and W09 must use
// the same formula. The lift limit carries the g-limit ramp
// (StepInput::g_ramp, W09): the ramped limit is what the autopilot clamp
// and the g_available read-back see; the command itself is never scaled.
// Thrust acts along the air velocity, so at zero airspeed it is dropped (the
// direction is undefined): a round started exactly at rest falls one step
// before it thrusts, then thrusts along the (tiny, downward) air velocity.
// spawn_munition adds no velocity for Rail, so W15 is the plan that gives a
// stationary launcher a muzzle velocity along the launch attitude.
// noexcept: the step is pure arithmetic on the inputs and the state.
void step_body(PointMass& s, const StepInput& in, double dt) noexcept;

// The body axis for seekers: the velocity direction rotated by `alpha`
// toward the lateral acceleration, in the plane they span. The gimbal limits
// of W10 (infrared) and W13 (radar) are measured from this, so a
// hard-turning missile uses up gimbal. With no velocity or no lateral
// acceleration the axis is the velocity direction (or zero when there is no
// velocity at all).
//
// Step 4 projects the command and the output on the *air* velocity (lift and
// drag act there), while this axis rotates the *ground* velocity (what the
// seeker sees the body do); under wind the two differ by about wind/speed
// radians. That is intended: PointMass carries no wind.
[[nodiscard]] sim::Vec3 body_axis(const PointMass& s) noexcept;

}  // namespace viper::weapons
