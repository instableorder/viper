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

#include <algorithm>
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

constexpr double kTurnInducedK = 0.01;

// The turn fixture: coasting only, flat drag tables (Cd0 = 0.05, induced
// factor K = 0.01), n_max 2 g. The g ceiling sets the turn rate at every
// speed of both altitudes the turn tests fly (the aerodynamic limit stays
// above it, checked in run_half_turn), so "constant g" holds exactly.
// Invented numbers.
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
    d.airframe.induced_k = flat(kTurnInducedK);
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

// Closed form of a constant-g, gravity-free turn with constant Cd0 and a
// constant induced factor K. With V the speed, a = a_lat, rho the density:
//   dV/dt = -k V^2 - c / V^2,   k = 0.5 rho S Cd0 / m  (zero-lift drag)
//   c / V^2 = K m a^2 / (qbar S) = 2 K m a^2 / (rho S V^2)  (induced drag,
//   CL = m a / (qbar S)),   so c = 2 K m a^2 / (rho S)
//   dtheta/dt = a / V  =>  du/dtheta = -2 (k u^2 + c) / a for u = V^2
//   => atan(u sqrt(k/c)) = atan(u0 sqrt(k/c)) - 2 sqrt(k c) theta / a.
double turn_speed_end(double height, double theta) {
    const fm::Air air = fm::isa(height);
    const double k = 0.5 * air.density * 0.013 * 0.05 / 90.0;
    const double a_lat = 2.0 * fm::kG0;
    const double c = 2.0 * kTurnInducedK * 90.0 * a_lat * a_lat / (air.density * 0.013);
    const double v0 = 680.5879;
    const double r = std::sqrt(k / c);
    const double angle = core::dm::atan(v0 * v0 * r) - 2.0 * std::sqrt(k * c) * theta / a_lat;
    return std::sqrt(core::dm::sin(angle) / core::dm::cos(angle) / r);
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
    CHECK(std::abs(decel - 6.8057) < 1e-4);  // the hand value, not only the rebuilt one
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
    CHECK(sim::norm(wp::body_axis(s) - down_axis) < 1e-15);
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
    // achieved acceleration is exactly that aerodynamic value. The body axis
    // is the velocity direction turned by alpha = CL_lim/cl_alpha = 0.2768
    // rad toward the lateral acceleration: its dot with v-hat is cos(alpha)
    // and with the acceleration direction sin(alpha).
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
    CHECK(std::abs(a_lim - 1.234) < 0.02);  // the hand value (speed has dropped ~1.4 m/s)
    CHECK(std::abs(sim::norm(s.accel_achieved) - a_lim) < 1e-9);
    CHECK(sim::norm(s.accel_achieved) < 0.05 * 30.0 * fm::kG0);  // nowhere near 30 g
    CHECK(std::abs(s.g_available - a_lim / fm::kG0) < 1e-12);
    CHECK(std::abs(s.alpha - cl_lim / 6.0) < 1e-9);  // alpha = CL_lim / cl_alpha
    const sim::Vec3 axis = wp::body_axis(s);
    const sim::Vec3 v_hat = sim::normalized(s.velocity);
    const sim::Vec3 turn_hat = sim::normalized(s.accel_achieved);
    CHECK(std::abs(sim::norm(axis) - 1.0) < 1e-12);
    CHECK(std::abs(sim::dot(axis, v_hat) - std::cos(s.alpha)) < 1e-12);
    // The lateral acceleration is perpendicular to v only up to the last
    // step's velocity change (~1e-4 rad here).
    CHECK(std::abs(sim::dot(axis, turn_hat) - std::sin(s.alpha)) < 1e-3);
    CHECK(sim::dot(axis, turn_hat) > 0.2);  // nose toward the turn
}

// 4. Speed lost over a 180-degree turn at constant g matches the closed form.
VIPER_TEST("munition: speed lost over a 180-degree turn at constant g matches the closed form") {
    // At mean sea level (derivation in turn_speed_end): rho = 1.225, S = 0.013,
    // Cd0 = 0.05, K = 0.01, m = 90 -> k = 4.4236e-6 1/m, c = 43,480 m^2/s^4;
    // a_lat = 2 g0 = 19.613; V0 = 680.588 (u0 = V0^2 = 463,200).
    //   sqrt(k/c) = 1.0087e-5, atan(u0 sqrt(k/c)) = atan(4.672) = 1.3599,
    //   2 sqrt(k c) pi / a_lat = 0.1405  =>  atan(u sqrt(k/c)) = 1.2194
    //   => u = tan(1.2194)/1.0087e-5, V(pi) = 520.1 m/s: the turn loses
    // 160.5 m/s, of which 8.75 m/s is induced drag (the Cd0-only closed form
    // gives 528.8). The g ceiling holds at the end too (a_aero = 47.9 > 19.6,
    // CL there 0.82 < 2). The run stops one step past pi; the comparison is
    // at the angle actually turned, and the 1% the plan asks is taken on the
    // speed LOST, not on the end speed. The autopilot output stays lateral
    // (re-projected after the lag), so no spurious forward acceleration
    // pollutes it; what remains is the Euler step's own a^2 dt/(2V) ~
    // 0.003 m/s^2 speed gain in a turn (inherent to the plan's step 7, baked
    // into the goldens later); the run measures 160.30 m/s lost against
    // 160.53 (0.14%).
    const TurnResult r = run_half_turn(0.0);
    CHECK(r.cap_held);
    CHECK(r.turn_rad >= core::dm::kPi && r.turn_rad < core::dm::kPi + 0.001);
    const double lost = 680.5879 - turn_speed_end(0.0, r.turn_rad);
    CHECK(std::abs(r.delta_speed - lost) / lost < 0.01);
    CHECK(std::abs(lost - 160.5) < 1.0);                  // the hand value at pi
    CHECK(r.speed_end < 600.0 && r.delta_speed > 100.0);  // the turn really happened
}

// 5. The same turn at twice the altitude loses less speed per degree but takes
// longer.
VIPER_TEST(
    "munition: the same turn at twice the altitude loses less speed per degree but takes "
    "longer") {
    // Same definition, speed and command; only the air differs: 5,000 m
    // against 10,000 m. rho = 0.7364 and 0.4135, so k = 2.6593e-6 and
    // 1.4932e-6, c = 72,327 and 128,808. The closed form ends the turns at
    // 561.1 m/s (5 km: 119.5 m/s lost, 0.66 m/s per degree) and 587.2 m/s
    // (10 km: 93.4 m/s lost, 0.52 m/s per degree), against 0.89 at sea
    // level. CL at the end of the 10 km turn is 1.90, still under the
    // ceiling 2, so the g cap holds all the way (cap_held checks it). The
    // turn rate a_lat/V is smaller higher up, so the same 180 degrees take
    // longer: 98.7 s at 5 km against 101.3 s (94.6 s at sea level).
    const TurnResult mid = run_half_turn(5000.0);
    const TurnResult high = run_half_turn(10000.0);
    CHECK(mid.cap_held && high.cap_held);
    const double lost_mid = 680.5879 - turn_speed_end(5000.0, mid.turn_rad);
    const double lost_high = 680.5879 - turn_speed_end(10000.0, high.turn_rad);
    CHECK(std::abs(mid.delta_speed - lost_mid) / lost_mid < 0.01);
    CHECK(std::abs(high.delta_speed - lost_high) / lost_high < 0.01);
    CHECK(std::abs(lost_mid - 119.5) < 1.0 && std::abs(lost_high - 93.4) < 1.0);
    CHECK(high.delta_speed / high.turn_rad < mid.delta_speed / mid.turn_rad);
    CHECK(high.seconds > mid.seconds);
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
    // deficit is zero, so the boost must vanish there too. The zeroed run
    // also pins the table value itself: dv m/dt = 10,000 N - drag, with
    // drag = qbar S cd0_on(M 0.312) = 0.5*0.7364*100^2*0.013*0.3173 =
    // 15.19 N (the difference of two runs would cancel the 10,000).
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

    const double mach = 100.0 / air_5000.sound_speed;
    const double drag = 0.5 * air_5000.density * 100.0 * 100.0 * 0.013 * (0.3 + mach / 0.9 * 0.05);
    CHECK(std::abs(drag - 15.19) < 0.01);
    CHECK(std::abs(fly(no_boost, air_5000) * 88.0 / dt - (10000.0 - drag)) < 1e-6);

    // No gas flow, no chamber pressure: a table row of zero thrust inside
    // the burn gives no altitude boost either.
    wp::WeaponDefinition tail_off = kestrel();
    for (double& y : tail_off.motor.thrust.y) {
        y = 0.0;
    }
    wp::WeaponDefinition tail_off_no_exit = tail_off;
    tail_off_no_exit.airframe.exit_area = 0.0;
    CHECK(std::abs(fly(tail_off, air_5000) - fly(tail_off_no_exit, air_5000)) < 1e-15);
    CHECK(fly(tail_off, air_5000) < 0.0);  // drag only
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
    //   burning 368.8 N, coasting 476.4 N.
    wp::WeaponDefinition def = kestrel();
    def.motor.burn_time = 10.0;
    for (double& y : def.motor.thrust.y) {
        y = 0.0;
    }
    def.airframe.mass_burnout = 90.0;
    def.airframe.recovery_drag_gain = 0.0;
    const fm::Air air = fm::isa(0.0);
    const double v0 = 340.293988026089;
    auto coast_decel = [&](const wp::WeaponDefinition& d, double age, double mass) {
        wp::StepInput in;
        in.def = &d;
        in.air = air;
        wp::PointMass s;
        s.velocity = {v0, 0.0, 0.0};
        s.age = age;
        const double vx = s.velocity.x;
        wp::step_body(s, in, 0.01);
        return (vx - s.velocity.x) / 0.01 * mass;  // the drag force, N
    };
    const double burning = coast_decel(def, 5.0, 90.0);    // age < 10: burning, cd0_on
    const double coasting = coast_decel(def, 10.0, 90.0);  // age >= 10: coasting, cd0_off
    const double qbar = 0.5 * air.density * v0 * v0;
    CHECK(std::abs(burning - qbar * 0.013 * 0.4) < 1e-6);
    CHECK(std::abs(coasting - qbar * 0.013 * (0.45 + (1.0 - 0.9) / (1.2 - 0.9) * 0.2)) < 1e-6);
    CHECK(coasting > burning);

    // Recovery drag: the shipped kestrel (gain 1, time 1 s, burn 5 s, 70 kg
    // after burnout) multiplies Cd0 by 1 + gain*clamp((age-5)/1, 0, 1):
    // 1 at burnout, 1.5 half a second later, 2 from 1 s on.
    //   base 476.4 N -> 476.4 (age 5), 714.6 (5.5), 952.8 (6, 7).
    const wp::WeaponDefinition& kes = kestrel();
    const double base = qbar * 0.013 * (0.45 + (1.0 - 0.9) / (1.2 - 0.9) * 0.2);
    CHECK(std::abs(base - 476.4) < 0.05);
    CHECK(std::abs(coast_decel(kes, 5.0, 70.0) - base) < 1e-6);
    CHECK(std::abs(coast_decel(kes, 5.5, 70.0) - 1.5 * base) < 1e-6);
    CHECK(std::abs(coast_decel(kes, 6.0, 70.0) - 2.0 * base) < 1e-6);
    CHECK(std::abs(coast_decel(kes, 7.0, 70.0) - 2.0 * base) < 1e-6);
    // A zero ramp time means the full gain at once.
    wp::WeaponDefinition instant = kestrel();
    instant.airframe.recovery_drag_time = 0.0;
    CHECK(std::abs(coast_decel(instant, 5.0, 70.0) - 2.0 * base) < 1e-6);
}

// 8. The autopilot output reaches 63% of a step command after autopilot_tau.
VIPER_TEST("munition: the autopilot output reaches 63% of a step command after autopilot_tau") {
    // A step command u through a first-order lag with autopilot_tau,
    // integrated explicitly with dt, is y(n dt) = u (1 - (1 - dt/tau)^n).
    // Kestrel's tau is 0.25 s; with dt = 0.01, after tau (n = 25):
    //   1 - 0.96^25 = 0.63963, against the continuous 1 - 1/e = 0.63213.
    // Command 2 m/s^2 lateral at sea level, M 1.0, coasting: the aerodynamic
    // limit (21.95 = 13.172 * 1.6667) and the rate limit (5 m/s^2 per step
    // against a lag step of 0.08 at most) are far away, so it is pure lag.
    const wp::WeaponDefinition& def = kestrel();
    wp::StepInput in;
    in.def = &def;
    in.air = fm::isa(0.0);
    in.accel_command = {0.0, 2.0, 0.0};
    wp::PointMass s;
    s.velocity = {340.293988026089, 0.0, 0.0};
    s.age = 5.0;
    for (int i = 0; i < 25; ++i) {
        wp::step_body(s, in, 0.01);
    }
    const double at_tau = sim::norm(s.accel_achieved);
    CHECK(at_tau >= 0.63 * 2.0);  // the acceptance claim
    CHECK(std::abs(at_tau - 2.0 * (1.0 - std::pow(0.96, 25))) < 0.001);
    // The output stays lateral to the air velocity (re-projected after the
    // lag): along-velocity part only from the velocity's own step-to-step
    // turn.
    CHECK(s.accel_achieved.y > 0.0 && std::abs(s.accel_achieved.x) < 0.01);
}

// 9. A large step command slews at accel_rate_limit, whatever dt is.
VIPER_TEST("munition: a large step command slews at the accel rate limit independent of dt") {
    // Kestrel, coasting, sea level, M 2 (V = 680.588 m/s): qbar = 283,710 Pa,
    // cl_max(2) = 1.6 - (0.8/2.8)*0.6 = 1.4286, so a_aero = 283,710 * 0.013 *
    // 1.4286 / 70 = 75.3 m/s^2 (7.7 g, under the 30 g airframe ceiling). A
    // 30 g command (294 m/s^2) is far above it, and the lag step (cmd - y) *
    // dt/tau is at least (294 - 75) * 0.04 = 8.8 m/s^2 at dt = 0.01, over the
    // rate cap R dt = 500 * 0.01 = 5 m/s^2: every step moves the output by
    // exactly R dt (10 m/s^2 at dt = 0.02, 2.5 at 0.005) until the clamp at
    // 75.3 binds, so at t = 0.1 s it is exactly R t = 50 m/s^2 at every dt.
    // (The lag phase, where the cap no longer binds, is the plan's discrete
    // first-order lag, y += (u - y) dt/tau; it is not dt-independent and
    // without exp() cannot be: only the slew phase is asserted.)
    const wp::WeaponDefinition& def = kestrel();
    auto slew = [&](double dt) {
        wp::StepInput in;
        in.def = &def;
        in.air = fm::isa(0.0);
        in.accel_command = {0.0, 30.0 * fm::kG0, 0.0};
        wp::PointMass s;
        s.velocity = {680.5879, 0.0, 0.0};
        s.age = 10.0;
        const int steps = static_cast<int>(std::lround(0.1 / dt));
        bool each_step_at_rate = true;
        for (int i = 0; i < steps; ++i) {
            const sim::Vec3 before = s.accel_achieved;
            wp::step_body(s, in, dt);
            // The re-projection takes ~1e-3 of a step at most (v turns 1e-4 rad).
            if (std::abs(sim::norm(s.accel_achieved - before) - 500.0 * dt) > 5e-3) {
                each_step_at_rate = false;
            }
        }
        CHECK(each_step_at_rate);
        return sim::norm(s.accel_achieved);
    };
    const double fine = slew(0.005);
    const double live = slew(0.01);
    const double coarse = slew(0.02);
    CHECK(std::abs(fine - 50.0) < 0.05);
    CHECK(std::abs(live - 50.0) < 0.05);
    CHECK(std::abs(coarse - 50.0) < 0.05);
    CHECK(std::abs(fine - coarse) < 0.05);
}

// 10. Burning at a partial command: alpha and the lift/thrust split.
VIPER_TEST("munition: a burning round pulling part of its limit shows the matching alpha") {
    // Kestrel at age 0.5 s (burning: 10,000 N, 88 kg), sea level, V = 300 m/s
    // along x, no gravity; autopilot lag and rate limit removed (tau 0, huge
    // rate) so one 0.001 s step lands exactly on the command. M = 0.88159,
    // qbar = 55,125 Pa, cl_max(M) = 2 - 0.88159/1.2*0.4 = 1.7061 (stall side
    // 6*0.35 = 2.1), so
    //   a_aero   = 55,125 * 0.013 * 1.7061 / 88   = 13.894 m/s^2
    //   a_thrust = 10,000 * sin(0.35) / 88        = 38.966 m/s^2
    //   a_lim    = 52.860 m/s^2 (the 30 g ceiling, 294.2, is far above).
    // Command half of it (26.430 m/s^2): the proportional split gives
    //   a_lift = 26.430 * 13.894 / 52.860 = 6.947 (thrust share 19.483),
    //   CL = a_lift m / (qbar S) = 0.85307 = half of CL_lim,
    //   alpha = CL / 6 = 0.14218 rad (41% of alpha_lim 0.35: cl_max binds
    //   before the stall angle, so the limit itself is alpha = 0.28436).
    // The old subtraction reading (26.430 - 38.966 < 0) would show alpha = 0.
    // Along the velocity the step has the thrust at cos(alpha) and the drag
    // with the induced term: cd0_on(M) = 0.3 + 0.88159/0.9*0.05 = 0.34898,
    // induced_k(M) = 0.2 + 0.88159/1.2*0.1 = 0.27347,
    //   cd = 0.34898 + 0.27347 * 0.85307^2 = 0.54799, drag = 392.70 N,
    //   dvx = (10,000 cos(0.14218) - 392.70) / 88 * 0.001 = 0.108027 m/s
    // (with cos(alpha) taken as 1 it would be 0.109174).
    wp::WeaponDefinition def = kestrel();
    def.airframe.autopilot_tau = 0.0;
    def.airframe.accel_rate_limit = 1e9;
    wp::StepInput in;
    in.def = &def;
    in.air = fm::isa(0.0);
    in.accel_command = {0.0, 26.42976, 0.0};
    wp::PointMass s;
    s.velocity = {300.0, 0.0, 0.0};
    s.age = 0.5;
    wp::step_body(s, in, 0.001);
    CHECK(std::abs(s.mass - 88.0) < 1e-12);
    CHECK(std::abs(s.g_available * fm::kG0 - 52.8595) < 1e-3);
    CHECK(std::abs(sim::norm(s.accel_achieved) - 26.42976) < 1e-9);
    CHECK(std::abs(s.alpha - 0.142178) < 1e-5);
    CHECK(std::abs(s.velocity.x - 300.0 - 0.108027) < 1e-6);

    // At the limit (a command far above it) CL = CL_lim and alpha = 0.28436.
    in.accel_command = {0.0, 1000.0, 0.0};
    wp::PointMass full;
    full.velocity = {300.0, 0.0, 0.0};
    full.age = 0.5;
    wp::step_body(full, in, 0.001);
    CHECK(std::abs(sim::norm(full.accel_achieved) - 52.8595) < 1e-3);
    CHECK(std::abs(full.alpha - 1.7061364 / 6.0) < 1e-5);
}

// 11. Wind: the air, not the ground, sets speed, drag and its direction.
VIPER_TEST("munition: wind enters the air data and the drag direction") {
    // Kestrel just after burnout (age 5, factor 1), 70 kg, ground velocity
    // (300, 0, 0) with a 100 m/s crosswind along +y: the air velocity is
    // (300, -100, 0), speed 316.228 m/s, M = 316.228/340.294 = 0.92928.
    // cd0_off(M) = 0.45 + (0.92928 - 0.9)/0.3 * 0.2 = 0.46952; qbar =
    // 0.5 * 1.225 * 316.228^2 = 61,250 Pa; drag = qbar * 0.013 * 0.46952 =
    // 373.86 N, along -air velocity: ground-frame accel = 373.86/70 *
    // (-0.94868, +0.31623) = (-5.067, +1.689) m/s^2. Over 0.01 s the
    // velocity changes by (-0.05067, +0.01689): the drag pushes the round
    // back toward the wind, dvy/dvx = -1/3, not zero as the ground velocity
    // alone would say.
    const wp::WeaponDefinition& def = kestrel();
    wp::StepInput in;
    in.def = &def;
    in.air = fm::isa(0.0);
    in.wind = {0.0, 100.0, 0.0};
    wp::PointMass s;
    s.velocity = {300.0, 0.0, 0.0};
    s.age = 5.0;
    wp::step_body(s, in, 0.01);
    const double speed = std::sqrt(300.0 * 300.0 + 100.0 * 100.0);
    CHECK(std::abs(s.speed - speed) < 1e-12);
    CHECK(std::abs(s.qbar - 0.5 * in.air.density * speed * speed) < 1e-9);
    const double mach = speed / in.air.sound_speed;
    const double cd0 = 0.45 + (mach - 0.9) / 0.3 * 0.2;
    const double decel = s.qbar * 0.013 * cd0 / 70.0;
    CHECK(std::abs(decel - 373.86 / 70.0) < 0.01);
    CHECK(std::abs(s.velocity.x - 300.0 + decel * 0.01 * 300.0 / speed) < 1e-9);
    CHECK(std::abs(s.velocity.y - decel * 0.01 * 100.0 / speed) < 1e-9);
    CHECK(s.velocity.z == 0.0);
}
