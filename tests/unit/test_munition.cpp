// Munition dynamics (W05 P1): the eight acceptance cases of
// docs/plans/W05-munition-dynamics.md, each with its hand calculation. The
// shipped test_round and kestrel are used where their numbers help; the cases
// needing an exact drag law or no drag use a fixture or the shipped data with
// one field changed, because new data files would need provenance and a
// fingerprint bump.
#include "test_harness.hpp"

#include <viper/core/dmath.hpp>
#include <viper/fm/atmosphere.hpp>
#include <viper/sim/vec.hpp>
#include <viper/weapons/body.hpp>
#include <viper/weapons/library.hpp>

#include <cmath>
#include <filesystem>

using namespace viper;
namespace wp = viper::weapons;

namespace {

const wp::WeaponLibrary& library() {
    static const wp::WeaponLibrary lib(std::filesystem::path(VIPER_DATA_DIR) / "weapons");
    return lib;
}

const wp::WeaponDefinition& kestrel() {
    static const wp::WeaponDefinition d = [&] {
        const auto t = library().find("kestrel");
        if (!t.has_value()) {
            CHECK(false);
            return library()[0];
        }
        return library()[*t];
    }();
    return d;
}

// One-row tables are constant at every Mach, so a fixture with flat tables
// has an exact drag law for the closed form to be compared against.
fm::Table1 flat(double value) {
    fm::Table1 t;
    t.x = {0.0};
    t.y = {value};
    return t;
}

// The turn fixture: coasting only, flat drag tables (Cd = 0.05, no induced
// drag), n_max 2 g. The g ceiling sets the turn rate at every speed of both
// altitudes the turn tests fly (the aerodynamic limit stays above it, checked
// in run_half_turn), so "constant g" holds exactly. Invented numbers.
wp::WeaponDefinition turn_fixture() {
    wp::WeaponDefinition d;
    d.codename = "turn_fixture";
    d.airframe.mass_launch = 90.0;
    d.airframe.mass_burnout = 90.0;
    d.airframe.reference_area = 0.013;
    d.airframe.n_max = 2.0;
    d.airframe.alpha_max = 0.5;
    d.airframe.alpha_max_burning = 0.5;
    d.airframe.cl_alpha = 6.0;
    d.airframe.autopilot_tau = 0.05;
    d.airframe.accel_rate_limit = 10000.0;
    d.airframe.exit_area = 0.0;
    d.airframe.cd0_on = flat(0.05);
    d.airframe.cd0_off = flat(0.05);
    d.airframe.induced_k = flat(0.0);
    d.airframe.cl_max = flat(2.0);
    d.airframe.recovery_drag_gain = 0.0;
    d.airframe.recovery_drag_time = 0.0;
    d.motor.kind = wp::Propulsion::None;
    d.motor.burn_time = 0.0;
    d.motor.thrust.x = {0.0};
    d.motor.thrust.y = {0.0};
    return d;
}

struct TurnResult {
    double delta_speed = 0.0;  // m/s lost over the turn
    double turn_rad = 0.0;     // rad turned; the run stops at or past pi
    double seconds = 0.0;      // sim time of the run
    double speed_end = 0.0;
    bool cap_held = false;  // the g ceiling set the acceleration all run
};

// Flies the fixture through a 180-degree turn at `height`: the command is
// re-aimed perpendicular to the velocity every step (what guidance does in
// W09) and is far above the limit, so the autopilot clamp, not the command,
// sets the turn rate. Gravity is zero so the motion stays in one plane and
// the closed form applies untouched; the gravity term is the drop test's job.
TurnResult run_half_turn(double height) {
    const wp::WeaponDefinition def = turn_fixture();
    wp::StepInput in;
    in.def = &def;
    in.air = fm::isa(height);
    wp::PointMass s;
    const double v0 = 680.5879;  // M 2 at sea level (a = 340.294 m/s)
    s.velocity = {v0, 0.0, 0.0};
    s.mass = 90.0;
    const double dt = 0.01;
    const double a_lat = 2.0 * fm::kG0;  // the fixture's g ceiling
    const sim::Vec3 plane_normal{0.0, 0.0, 1.0};
    TurnResult r;
    bool cap_held = true;
    int steps = 0;
    while (r.turn_rad < core::dm::kPi && steps < 30000) {
        const sim::Vec3 v = s.velocity;  // perpendicular to v, in the plane
        in.accel_command = sim::normalized(sim::cross(v, plane_normal)) * 1000.0;
        wp::step_body(s, in, dt);
        const sim::Vec3 v2 = s.velocity;
        r.turn_rad += core::dm::atan2(std::abs(sim::cross(v, v2).z), sim::dot(v, v2));
        // After the autopilot's start-up the clamp must hold the acceleration
        // at the ceiling exactly; if the aerodynamic limit took over, the
        // closed form would not apply and the test must fail.
        if (steps >= 10 && std::abs(sim::norm(s.accel_achieved) - a_lat) > 1e-9) {
            cap_held = false;
        }
        r.seconds += dt;
        ++steps;
    }
    CHECK(steps < 30000);
    r.delta_speed = v0 - sim::norm(s.velocity);
    r.speed_end = sim::norm(s.velocity);
    r.cap_held = cap_held && steps >= 10;
    return r;
}

// Closed form of a constant-g, gravity-free turn with constant Cd:
//   dV/dt = -k V^2, k = 0.5 rho S Cd / m;  dtheta/dt = a_lat / V
//   => dV/dtheta = -k V^3 / a_lat  =>  1/V(theta)^2 = 1/V0^2 + 2 k theta/a_lat
double turn_speed_end(double height, double theta) {
    const fm::Air air = fm::isa(height);
    const double k = 0.5 * air.density * 0.013 * 0.05 / 90.0;
    const double a_lat = 2.0 * fm::kG0;
    const double v0 = 680.5879;
    return 1.0 / std::sqrt(1.0 / (v0 * v0) + 2.0 * k * theta / a_lat);
}

}  // namespace

// 1. Drag deceleration at one Mach number at sea level.
VIPER_TEST("munition: drag deceleration at one Mach number at sea level") {
    // Kestrel coasting at M 1.0, mean sea level. isa(0): rho = 1.225,
    // a = sqrt(1.4*287.05287*288.15) = 340.294, so V = M a = 340.294 and
    // qbar = 0.5 rho V^2 = 70,927.5 Pa. At age = burn_time = 5 s the motor
    // has just stopped (recovery factor 1, mass = burnout 70 kg) and
    // cd0_off(1.0) = 0.45 + (1.0-0.9)/(1.2-0.9)*(0.65-0.45) = 0.516667. No
    // command, so CL = 0, Cd = cd0_off. Decel = qbar S Cd/m
    //   = 70,927.5 * 0.013 * 0.516667 / 70 = 6.8057 m/s^2.
    // One 0.01 s step must remove decel*dt from the speed along -velocity.
    const wp::WeaponDefinition& def = kestrel();
    wp::StepInput in;
    in.def = &def;
    in.air = fm::isa(0.0);
    const double v0 = 340.293988026089;  // exactly one Mach at sea level
    wp::PointMass s;
    s.velocity = {v0, 0.0, 0.0};
    s.mass = 70.0;
    s.age = 5.0;
    const double qbar = 0.5 * in.air.density * v0 * v0;
    const double cd0 = 0.45 + (1.0 - 0.9) / (1.2 - 0.9) * (0.65 - 0.45);
    const double decel = qbar * 0.013 * cd0 / 70.0;
    wp::step_body(s, in, 0.01);
    CHECK(std::abs(v0 - s.velocity.x - decel * 0.01) < 1e-9);
    CHECK(s.velocity.y == 0.0 && s.velocity.z == 0.0);
    CHECK(std::abs(s.qbar - qbar) < 1e-9);
    CHECK(std::abs(s.mach - 1.0) < 1e-9);
}

// 2. Vertical drop over 10 s without drag.
VIPER_TEST("munition: a round with no reference area free-falls for 10 s") {
    // The plan's test definition: the shipped test_round with its reference
    // area zeroed. S = 0 makes drag exactly 0; no motor, no command, so the
    // only acceleration is gravity along down. Semi-implicit Euler over
    // N = 1000 steps of dt = 0.01:
    //   v_N = -g0 N dt = -98.0665 m/s
    //   z_N = -g0 dt^2 N(N+1)/2 = -9.80665*0.0001*1000*1001/2 = -490.8228 m
    // The (N+1)/2 (vs the exact -g0 t^2/2 = -490.3325 m) is the integrator's
    // own half step, not a bug: this checks the plan's integrator, not Galileo.
    const auto type = library().find("test_round");
    CHECK(type.has_value());
    if (!type.has_value()) {
        return;
    }
    wp::WeaponDefinition def = library()[*type];
    def.airframe.reference_area = 0.0;
    wp::StepInput in;
    in.def = &def;
    in.air = fm::isa(0.0);
    in.down = {0.0, 0.0, -1.0};
    wp::PointMass s;
    s.mass = 100.0;
    CHECK(wp::body_axis(s) == sim::Vec3{});  // at rest: no direction
    for (int i = 0; i < 1000; ++i) {
        wp::step_body(s, in, 0.01);
    }
    CHECK(std::abs(s.velocity.z + 98.0665) < 1e-9);
    CHECK(s.velocity.x == 0.0 && s.velocity.y == 0.0);
    CHECK(std::abs(s.ecef.z + 490.8228325) < 1e-6);
    CHECK(s.ecef.x == 0.0 && s.ecef.y == 0.0);
    CHECK(std::abs(s.age - 10.0) < 1e-9);
    CHECK(std::isfinite(s.qbar) && s.qbar >= 0.0);
    const sim::Vec3 down_axis{0.0, 0.0, -1.0};  // straight down, no lateral g
    CHECK(wp::body_axis(s) == down_axis);
}

// 3. A 30 g command at low qbar is limited to the aerodynamic value.
VIPER_TEST("munition: a 30 g command at low qbar is limited to the aerodynamic value") {
    // Kestrel coasting at 20 km, V = 300 m/s. isa(20 km): rho = 0.0889,
    // a = 295.07, M = 1.0167, qbar = 0.5*0.0889*300^2 = 4,001 Pa.
    // cl_max(1.0167) = 2 + (1.0167/1.2)(1.6-2) = 1.661; stall side
    // cl_alpha*alpha_max = 6*0.35 = 2.1, so CL_lim = 1.661.
    //   a_aero = qbar S CL_lim/m = 4,001*0.013*1.661/70 = 1.234 m/s^2 = 0.126 g.
    // No motor, so no thrust part; the 30 g command (294.2 m/s^2) is far
    // above it and the clamp binds every step. After 1 s (four taus) the
    // achieved acceleration is exactly that aerodynamic value.
    const wp::WeaponDefinition& def = kestrel();
    wp::StepInput in;
    in.def = &def;
    in.air = fm::isa(20000.0);
    wp::PointMass s;
    s.velocity = {300.0, 0.0, 0.0};
    s.mass = 70.0;
    s.age = 10.0;  // coasting
    in.accel_command = {0.0, 30.0 * fm::kG0, 0.0};
    for (int i = 0; i < 200; ++i) {
        wp::step_body(s, in, 0.005);
    }
    // CL_lim from the step's own Mach output, then a_lim = qbar S CL_lim/m.
    const double cl_lim = std::min(
        s.mach >= 1.2 ? 1.6 - (s.mach - 1.2) / (4.0 - 1.2) * 0.6 : 2.0 + s.mach / 1.2 * (1.6 - 2.0),
        6.0 * 0.35);
    const double a_lim = s.qbar * 0.013 * cl_lim / s.mass;
    CHECK(std::abs(sim::norm(s.accel_achieved) - a_lim) < 1e-9);
    CHECK(sim::norm(s.accel_achieved) < 0.05 * 30.0 * fm::kG0);  // nowhere near 30 g
    CHECK(std::abs(s.g_available - a_lim / fm::kG0) < 1e-12);
    CHECK(std::abs(s.alpha - cl_lim / 6.0) < 1e-9);  // alpha = CL_lim / cl_alpha
}

// 4. Speed lost over a 180-degree turn at constant g matches the closed form.
VIPER_TEST("munition: speed lost over a 180-degree turn at constant g matches the closed form") {
    // At mean sea level (derivation in turn_speed_end): rho = 1.225, S = 0.013,
    // Cd = 0.05, m = 90 -> k = 4.4236e-6 1/m; a_lat = 2 g0 = 19.613; V0 = 680.588.
    //   1/V(pi)^2 = 1/680.588^2 + 2 k pi/a_lat = 2.1589e-6 + 1.4167e-6 = 3.5756e-6
    //   => V(pi) = 528.8 m/s, so the turn loses 151.8 m/s; the g ceiling holds
    // at the end too (a_aero = 49.5 > 19.6). The run stops one step past pi;
    // the comparison is at the angle actually turned, within 1% as the plan asks.
    const TurnResult r = run_half_turn(0.0);
    CHECK(r.cap_held);
    CHECK(r.turn_rad >= core::dm::kPi && r.turn_rad < core::dm::kPi + 0.001);
    const double expected = turn_speed_end(0.0, r.turn_rad);
    CHECK(std::abs(r.speed_end - expected) / expected < 0.01);
    CHECK(r.speed_end < 600.0 && r.delta_speed > 100.0);  // the turn really happened
}

// 5. The same turn at twice the altitude loses less speed per degree but takes
// longer.
VIPER_TEST(
    "munition: the same turn at twice the altitude loses less speed per degree but takes "
    "longer") {
    // Same definition, speed and command; only the air differs. At 10 km
    // rho = 0.4135, so k = 1.4932e-6 and the closed form ends the turn at
    // 615.8 m/s: 64.8 m/s lost, 0.36 m/s per degree against 0.84 at sea
    // level. The turn rate a_lat/V is smaller everywhere, so the same 180
    // degrees take longer: about 104 s against 96 s.
    const TurnResult low = run_half_turn(0.0);
    const TurnResult high = run_half_turn(10000.0);
    CHECK(low.cap_held && high.cap_held);
    CHECK(std::abs(low.speed_end - turn_speed_end(0.0, low.turn_rad)) / low.speed_end < 0.01);
    CHECK(std::abs(high.speed_end - turn_speed_end(10000.0, high.turn_rad)) / high.speed_end <
          0.01);
    CHECK(high.delta_speed / high.turn_rad < low.delta_speed / low.turn_rad);
    CHECK(high.seconds > low.seconds);
}

// 6. Thrust at altitude exceeds sea-level thrust by dp times exit_area.
VIPER_TEST("munition: thrust at altitude exceeds sea-level thrust by dp times exit_area") {
    // Kestrel burning at age 0.5 s of its 5 s burn: the thrust table reads
    // 10,000 N; mass is linear 90 -> 70 kg, so 90 - 20*0.5/5 = 88 kg. At
    // 5,000 m isa gives p = 54,048 Pa, so the boost is
    // (101,325 - 54,048)*0.005 = 236.4 N. Fly one 0.001 s step at 100 m/s
    // (alpha = 0, cos(alpha) = 1) in the same air, once with the shipped
    // exit_area and once with it zeroed: the speed changes differ by
    // boost*dt/m = 236.4*0.001/88 = 0.0026862 m/s, exactly. At sea level the
    // deficit is zero, so the boost must vanish there too.
    const double dt = 0.001;
    auto fly = [&](const wp::WeaponDefinition& def, const fm::Air& air) {
        wp::StepInput in;
        in.def = &def;
        in.air = air;
        wp::PointMass s;
        s.velocity = {100.0, 0.0, 0.0};
        s.age = 0.5;
        wp::step_body(s, in, dt);
        return s.velocity.x - 100.0;
    };
    const wp::WeaponDefinition& high = kestrel();
    wp::WeaponDefinition no_boost = kestrel();
    no_boost.airframe.exit_area = 0.0;
    const fm::Air air_5000 = fm::isa(5000.0);
    const double dv_boost = fly(high, air_5000) - fly(no_boost, air_5000);
    const double expected = (fm::kSeaLevelPressure - air_5000.pressure) * 0.005 * dt / 88.0;
    CHECK(std::abs(dv_boost - expected) < 1e-12);
    CHECK(dv_boost > 0.0);
    const fm::Air air_sea = fm::isa(0.0);
    CHECK(std::abs(fly(high, air_sea) - fly(no_boost, air_sea)) < 1e-12);
}

// 7. Coasting drag is higher than burning drag at the same Mach.
VIPER_TEST("munition: coasting drag is higher than burning drag at the same Mach") {
    // The kestrel's coasting Cd0 table sits above its burning one over the
    // whole Mach range. A naive burn-vs-coast comparison is confounded (the
    // burn adds thrust and burns mass), so silence the motor of a copy (zero
    // thrust rows, burn_time 10 s, burnout mass = launch mass, recovery gain
    // 0) and keep the shipped Cd tables: both runs fly at M 1.0, sea level,
    // 90 kg, zero thrust, differing only in Cd.
    //   cd0_on(1.0) = 0.35 + (1/3)*0.15 = 0.4;  cd0_off(1.0) = 0.516667.
    //   qbar = 70,927.5 Pa, S = 0.013, CL = 0 -> Drag = qbar S Cd:
    //   burning 368.8 N, coasting 476.3 N.
    wp::WeaponDefinition def = kestrel();
    def.motor.burn_time = 10.0;
    for (double& y : def.motor.thrust.y) {
        y = 0.0;
    }
    def.airframe.mass_burnout = 90.0;
    def.airframe.recovery_drag_gain = 0.0;
    const fm::Air air = fm::isa(0.0);
    const double v0 = 340.293988026089;
    auto coast_decel = [&](double age) {
        wp::StepInput in;
        in.def = &def;
        in.air = air;
        wp::PointMass s;
        s.velocity = {v0, 0.0, 0.0};
        s.age = age;
        s.mass = 90.0;
        const double vx = s.velocity.x;
        wp::step_body(s, in, 0.01);
        return (vx - s.velocity.x) / 0.01 * s.mass;  // the drag force, N
    };
    const double burning = coast_decel(5.0);    // age < 10: burning, cd0_on
    const double coasting = coast_decel(10.0);  // age >= 10: coasting, cd0_off
    const double qbar = 0.5 * air.density * v0 * v0;
    CHECK(std::abs(burning - qbar * 0.013 * 0.4) < 1e-6);
    CHECK(std::abs(coasting - qbar * 0.013 * (0.45 + (1.0 - 0.9) / (1.2 - 0.9) * 0.2)) < 1e-6);
    CHECK(coasting > burning);
}

// 8. The autopilot output reaches 63% of a step command after autopilot_tau.
VIPER_TEST("munition: the autopilot output reaches 63% of a step command after autopilot_tau") {
    // A step command u through a first-order lag with autopilot_tau,
    // integrated explicitly with dt, is y(n dt) = u (1 - (1 - dt/tau)^n).
    // Kestrel's tau is 0.25 s; with dt = 0.01, after tau (n = 25):
    //   1 - 0.96^25 = 0.63963, against the continuous 1 - 1/e = 0.63213.
    // Command 2 m/s^2 lateral at sea level, M 1.0, coasting: the aerodynamic
    // limit (22.8) and rate limit (5/step) are far away, so it is pure lag.
    const wp::WeaponDefinition& def = kestrel();
    wp::StepInput in;
    in.def = &def;
    in.air = fm::isa(0.0);
    in.accel_command = {0.0, 2.0, 0.0};
    wp::PointMass s;
    s.velocity = {340.293988026089, 0.0, 0.0};
    s.mass = 70.0;
    s.age = 5.0;
    for (int i = 0; i < 25; ++i) {
        wp::step_body(s, in, 0.01);
    }
    const double at_tau = sim::norm(s.accel_achieved);
    CHECK(at_tau >= 0.63 * 2.0);  // the acceptance claim
    CHECK(std::abs(at_tau - 2.0 * (1.0 - std::pow(0.96, 25))) < 0.001);
    // The command stays lateral: the autopilot only shaves the tiny
    // along-velocity component the curving velocity picks up.
    CHECK(s.accel_achieved.y > 0.0 && std::abs(s.accel_achieved.x) < 0.01);
}