#include "weapons_internal.hpp"

#include <viper/core/dmath.hpp>
#include <viper/weapons/body.hpp>

namespace viper::weapons {
namespace {

// Floors for the divisions the plan does not leave open. They sit far below
// any physical value, so they only bite on a degenerate state (a round at
// rest, a definition with no area); there the outputs are meaningless
// anyway and must merely stay finite. The air-velocity floor kMinSpeed is
// the shared one from weapons_internal.hpp (guidance uses the same floor for
// its own velocity direction).
constexpr double kMinQbarArea = 1e-6;  // N, qbar * area in the CL read-back
constexpr double kMinMass = 1e-6;      // kg
constexpr double kMinArea = 1e-9;      // m^2
constexpr double kMinSound = 1.0;      // m/s
constexpr double kMinAccel = 1e-9;     // m/s^2, in body_axis

constexpr double dmin(double a, double b) noexcept {
    return a < b ? a : b;
}
constexpr double dmax(double a, double b) noexcept {
    return a > b ? a : b;
}

// fm::Table1 with one row is constant at every input; an empty table (a
// definition built without one) reads as 0 instead of indexing out of bounds.
double table_at(const fm::Table1& t, double at) noexcept {
    return t.x.empty() ? 0.0 : t(at);
}

}  // namespace

void step_body(PointMass& s, const StepInput& in, double dt) noexcept {
    const WeaponDefinition& def = *in.def;
    const Airframe& frame = def.airframe;
    const Motor& motor = def.motor;

    // 1. Motor. Thrust from the table at the current age, lifted by the
    // pressure deficit at altitude (the nozzle expands further where the air
    // is thinner) and zero once the burn is over. The boost needs gas flow,
    // so a table row of zero thrust (tail-off inside the burn) gives no
    // boost either. An unpowered definition ships a zero thrust table and
    // burn_time 0, so it never burns. Mass falls linearly from launch to
    // burnout over the burn; burning implies age < burn_time, so the
    // division is safe.
    const bool burning = s.age < motor.burn_time;
    double mass = frame.mass_burnout;
    double thrust = 0.0;
    if (burning) {
        const double frac = s.age / motor.burn_time;
        mass = frame.mass_launch + (frame.mass_burnout - frame.mass_launch) * frac;
        const double table = table_at(motor.thrust, s.age);
        if (table > 0.0) {
            // Below mean sea level the deficit is negative and lowers the
            // thrust; the total is clamped at zero, a motor does not pull.
            thrust = dmax(table + (fm::kSeaLevelPressure - in.air.pressure) * frame.exit_area, 0.0);
        }
    }

    // 2. Air data. Everything aerodynamic sees the air mass, not the ground:
    // subtract the wind before anything else.
    const sim::Vec3 air_velocity = s.velocity - in.wind;
    const double speed = sim::norm(air_velocity);
    const double mach = speed / dmax(in.air.sound_speed, kMinSound);
    const double qbar = 0.5 * in.air.density * speed * speed;

    // 3. Lift limit. Thrust vectoring only changes the usable angle of
    // attack while the motor burns. The limit is the smaller of the
    // coefficient ceiling and the stall angle's lift; while burning, the
    // thrust deflected by alpha_lim adds directly to it. The g ceiling of
    // the airframe caps both.
    const double alpha_lim =
        burning && motor.thrust_vectoring ? frame.alpha_max_burning : frame.alpha_max;
    const double cl_lim = dmin(table_at(frame.cl_max, mach), frame.cl_alpha * alpha_lim);
    const double inv_mass = 1.0 / dmax(mass, kMinMass);
    const double a_aero = qbar * frame.reference_area * cl_lim * inv_mass;
    const double a_thrust = burning ? thrust * core::dm::sin(alpha_lim) * inv_mass : 0.0;
    const double a_lim = dmin(frame.n_max * fm::kG0, a_aero + a_thrust);
    // The g-limit ramp (W09, owner decision): the guidance authority ramps
    // in after the unlock, scaling the lift limit — never the command. The
    // ramped limit is what the autopilot clamp (step 4) and the g_available
    // read-back see; the lift/thrust split of step 5 is a proportion of the
    // two limits, so the ramp reaches the achieved acceleration through the
    // clamp alone. 1.0 (the default) is no ramp. The ramp is a fraction of
    // the full limit, clamped to [0, 1] here so a bad value cannot reverse
    // the achieved acceleration (negative) or lift the limit past n_max
    // (above 1). Only g_ramp_factor feeds it today (always in [0, 1]), so
    // the clamp never binds in a live flight; it is a guard, and valid
    // inputs are unchanged byte for byte.
    const double ramp = dmax(0.0, dmin(1.0, in.g_ramp));
    const double a_lim_ramped = a_lim * ramp;

    // 4. Autopilot. The command is lateral: drop any component along the
    // air velocity (that would be the motor's or the drag's job). The output
    // then moves toward it by a first-order lag step, (cmd - y) * dt / tau
    // (capped at 1 so a step no longer than the lag settles on the command
    // instead of ringing past it; tau 0 is instantaneous). The rate limit
    // caps that step at accel_rate_limit * dt, so a large command slews at
    // exactly the limit whatever dt is, and a small one is pure lag. (The
    // lag phase itself still depends on dt a little: it is the plan's
    // discrete lag, without exp().) A rate limit of 0 allows no change at
    // all, the literal reading that keeps a frozen autopilot frozen; a
    // negative one would reverse the step, so it is held at 0. The result
    // is projected onto the plane perpendicular to the air velocity again,
    // because the lag drags the old output (and the rotating command) a
    // little along the velocity, and `accel_achieved` is lateral by
    // definition; left in, a turning round would gain ~a^2 tau/V of free
    // forward acceleration. Last, the magnitude is clamped to the limit.
    sim::Vec3 cmd = in.accel_command;
    const bool has_air_velocity = speed > kMinSpeed;
    const double speed_sq = speed * speed;
    if (has_air_velocity) {
        cmd = cmd - air_velocity * (sim::dot(cmd, air_velocity) / speed_sq);
    }
    const double lag =
        frame.autopilot_tau > 0.0 && dt > 0.0 ? dmin(dt / frame.autopilot_tau, 1.0) : 1.0;
    sim::Vec3 change = (cmd - s.accel_achieved) * lag;
    const double change_norm = sim::norm(change);
    const double max_change = dmax(frame.accel_rate_limit, 0.0) * dt;
    if (change_norm > 0.0 && change_norm > max_change) {
        change = change * (max_change / change_norm);
    }
    sim::Vec3 target = s.accel_achieved + change;
    if (has_air_velocity) {
        target = target - air_velocity * (sim::dot(target, air_velocity) / speed_sq);
    }
    const double target_norm = sim::norm(target);
    if (target_norm > a_lim_ramped && target_norm > 0.0) {
        target = target * (a_lim_ramped / target_norm);
    }
    s.accel_achieved = target;
    s.g_available = a_lim_ramped / fm::kG0;

    // 5. Lift and drag. Read the lift the turn needs back as a CL and an
    // angle of attack. The limit a_lim is made of two parts that both grow
    // with alpha: the wing's a_aero = qbar S CL_lim / m (lift, CL ~ alpha)
    // and, while burning, the deflected thrust a_thrust = T sin(alpha_lim)
    // / m (~ alpha). The achieved acceleration is split between them in the
    // proportion of the two limits:
    //   a_lift = |accel_achieved| * a_aero / max(a_aero + a_thrust, floor)
    // At the limit that gives CL = CL_lim (alpha equals alpha_lim only when
    // the alpha limit sets CL_lim; where the cl_max table binds, less);
    // below it alpha is linear in the g pulled, and a burning round pulling
    // a little uses a little gimbal instead of none (subtracting the full
    // thrust part first would show alpha = 0 up to ~4 g on the kestrel).
    // Induced drag and body_axis (W10/W13 gimbal accounting) follow from
    // this alpha, so W07/W09 must use the same formula. cl_alpha 0 means no
    // lift curve, so alpha is undefined and stays 0.
    const double area = dmax(frame.reference_area, kMinArea);
    const double a_lift = sim::norm(s.accel_achieved) * a_aero / dmax(a_aero + a_thrust, kMinAccel);
    const double cl = a_lift * mass / dmax(qbar * area, kMinQbarArea);
    const double alpha = frame.cl_alpha > 0.0 ? cl / frame.cl_alpha : 0.0;
    s.alpha = alpha;

    // Cd0 from the burning or coasting table. After burnout the recovery
    // profile multiplies it from 1 up to 1 + gain over recovery_drag_time
    // (fins and controls fold out only once the motor has pushed them out);
    // a zero time means the full gain at once. Induced drag follows CL^2.
    double cd0 = burning ? table_at(frame.cd0_on, mach) : table_at(frame.cd0_off, mach);
    if (!burning && frame.recovery_drag_gain != 0.0) {
        const double t = frame.recovery_drag_time > 0.0
                             ? (s.age - motor.burn_time) / frame.recovery_drag_time
                             : 1.0;
        cd0 *= 1.0 + frame.recovery_drag_gain * dmin(dmax(t, 0.0), 1.0);
    }
    const double cd = cd0 + table_at(frame.induced_k, mach) * cl * cl;

    // 6. Sum. Thrust acts along the air velocity, reduced by cos(alpha) (the
    // body sits at the angle of attack); drag opposes the air velocity; the
    // autopilot's lateral acceleration and gravity complete the sum. Thrust
    // and drag are forces, so they enter as accelerations over the mass of
    // this step. At a standstill the air-velocity direction is undefined, so
    // only the lateral acceleration and gravity act.
    sim::Vec3 accel = s.accel_achieved + in.down * fm::kG0;
    if (has_air_velocity) {
        const sim::Vec3 dir = air_velocity * (1.0 / speed);
        accel = accel + dir * ((thrust * core::dm::cos(alpha) - qbar * frame.reference_area * cd) *
                               inv_mass);
    }

    // 7. Integrate. Semi-implicit Euler: velocity first, then position with
    // the new velocity, so the round never lags a step behind on energy.
    // Age advances last: the motor read it at the start of the step.
    s.velocity = s.velocity + accel * dt;
    s.ecef = s.ecef + s.velocity * dt;
    s.age += dt;
    // Outputs of this step, as of its start: speed, mach and qbar are the air
    // data before the velocity update above.
    s.mass = mass;
    s.speed = speed;
    s.mach = mach;
    s.qbar = qbar;
}

sim::Vec3 body_axis(const PointMass& s) noexcept {
    const double speed = sim::norm(s.velocity);
    if (speed <= kMinSpeed) {
        return {};
    }
    const sim::Vec3 v_hat = s.velocity * (1.0 / speed);
    // The lateral acceleration, made perpendicular to the velocity (the
    // autopilot already removed that component, but the velocity moved
    // since), and normalised.
    sim::Vec3 side = s.accel_achieved - v_hat * sim::dot(s.accel_achieved, v_hat);
    const double side_norm = sim::norm(side);
    if (side_norm <= kMinAccel) {
        return v_hat;
    }
    side = side * (1.0 / side_norm);
    // Rotate the velocity direction toward the lateral acceleration by the
    // angle of attack: the way the nose points while the round turns.
    return v_hat * core::dm::cos(s.alpha) + side * core::dm::sin(s.alpha);
}

}  // namespace viper::weapons
