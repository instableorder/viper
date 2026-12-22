// Munition dynamics (W05 P1 and P2). P1: the eight acceptance cases of
// docs/plans/W05-munition-dynamics.md, each with its hand calculation. The
// shipped test_round and kestrel are used where their numbers help; the cases
// needing an exact drag law or no drag use a fixture or the shipped data with
// one field changed, because new data files would need provenance and a
// fingerprint bump.
#include "test_harness.hpp"

#include <viper/core/dmath.hpp>
#include <viper/fm/atmosphere.hpp>
#include <viper/sim/components.hpp>
#include <viper/sim/geo.hpp>
#include <viper/sim/snapshot.hpp>
#include <viper/sim/vec.hpp>
#include <viper/sim/world.hpp>
#include <viper/weapons/body.hpp>
#include <viper/weapons/fuze.hpp>
#include <viper/weapons/guidance.hpp>
#include <viper/weapons/library.hpp>
#include <viper/weapons/munition.hpp>
#include <viper/world/components.hpp>
#include <viper/world/environment.hpp>
#include <viper/world/ids.hpp>

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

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

    // Recovery drag: the shipped kestrel (gain 2, time 1 s, burn 5 s, 70 kg
    // after burnout) multiplies Cd0 by 1 + gain*clamp((age-5)/1, 0, 1):
    // 1 at burnout, 2 half a second later, 3 from 1 s on.
    //   base 476.4 N -> 476.4 (age 5), 952.8 (5.5), 1429.2 (6, 7).
    const wp::WeaponDefinition& kes = kestrel();
    const double base = qbar * 0.013 * (0.45 + (1.0 - 0.9) / (1.2 - 0.9) * 0.2);
    CHECK(std::abs(base - 476.4) < 0.05);
    CHECK(std::abs(coast_decel(kes, 5.0, 70.0) - base) < 1e-6);
    CHECK(std::abs(coast_decel(kes, 5.5, 70.0) - 2.0 * base) < 1e-6);
    CHECK(std::abs(coast_decel(kes, 6.0, 70.0) - 3.0 * base) < 1e-6);
    CHECK(std::abs(coast_decel(kes, 7.0, 70.0) - 3.0 * base) < 1e-6);
    // A zero ramp time means the full gain at once.
    wp::WeaponDefinition instant = kestrel();
    instant.airframe.recovery_drag_time = 0.0;
    CHECK(std::abs(coast_decel(instant, 5.0, 70.0) - 3.0 * base) < 1e-6);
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

// --- W05 P2: the entity, the spawn and the weapons.dynamics system -----------

namespace {

namespace wd = viper::world;
constexpr double kLat = 36.6;
constexpr double kLon = -115.5;
constexpr double kDeg = 0.017453292519943295;

// Rotation with these body axes (ECEF unit vectors) as a quaternion.
sim::Quat quat_from_axes(const sim::Vec3& x, const sim::Vec3& y, const sim::Vec3& z) {
    const double tr = x.x + y.y + z.z;
    sim::Quat q;
    if (tr > 0.0) {
        const double s = std::sqrt(tr + 1.0) * 2.0;
        q = {0.25 * s, (y.z - z.y) / s, (z.x - x.z) / s, (x.y - y.x) / s};
    } else if (x.x > y.y && x.x > z.z) {
        const double s = std::sqrt(1.0 + x.x - y.y - z.z) * 2.0;
        q = {(y.z - z.y) / s, 0.25 * s, (y.x + x.y) / s, (z.x + x.z) / s};
    } else if (y.y > z.z) {
        const double s = std::sqrt(1.0 + y.y - x.x - z.z) * 2.0;
        q = {(z.x - x.z) / s, (y.x + x.y) / s, 0.25 * s, (z.y + y.z) / s};
    } else {
        const double s = std::sqrt(1.0 + z.z - x.x - y.y) * 2.0;
        q = {(x.y - y.x) / s, (z.x + x.z) / s, (z.y + y.z) / s, 0.25 * s};
    }
    return sim::normalized(q);
}

// The local frame at the test site.
struct Site {
    sim::geo::NedFrame ned;
    sim::Vec3 at(double height) const {
        return sim::geo::to_ecef(
            {sim::radians(kLat * kDeg), sim::radians(kLon * kDeg), sim::metres(height)});
    }
    Site() { ned = sim::geo::ned_frame(sim::radians(kLat * kDeg), sim::radians(kLon * kDeg)); }
    // Body x along `forward` (a horizontal-ish ECEF direction), z as near
    // local down as it can be.
    sim::Quat attitude(const sim::Vec3& forward) const {
        const sim::Vec3 x = sim::normalized(forward);
        const sim::Vec3 z = sim::normalized(ned.down - x * sim::dot(ned.down, x));
        return quat_from_axes(x, sim::cross(z, x), z);
    }
};

// A scratch library: test_round copied under `name` with weapon.csv edits
// ("key,old" -> "key,new" on the key's line), loaded and then deleted.
struct Fixture {
    std::unique_ptr<wp::WeaponLibrary> lib;
    Fixture(const char* name, const std::vector<std::pair<std::string, std::string>>& edits,
            bool with_kestrel = false, const char* source = "test_round") {
        namespace fs = std::filesystem;
        static int n = 0;
        const fs::path root =
            fs::temp_directory_path() / ("viper_munition_test_" + std::to_string(n++));
        fs::remove_all(root);
        fs::create_directories(root);
        const fs::path data = fs::path(VIPER_DATA_DIR) / "weapons";
        fs::copy(data / source, root / name, fs::copy_options::recursive);
        if (with_kestrel) {
            fs::copy(data / "kestrel", root / "kestrel", fs::copy_options::recursive);
            fs::copy(data / "test_round", root / "test_round", fs::copy_options::recursive);
        }
        std::ifstream in(root / name / "weapon.csv");
        std::stringstream ss;
        ss << in.rdbuf();
        std::string text = ss.str();
        in.close();
        for (const auto& [name_or_word, value] : edits) {
            // "key" edits the value column, "@key" the kind word in the
            // unit column (launch, propulsion, ...).
            const bool word = name_or_word.front() == '@';
            const std::string key = word ? name_or_word.substr(1) : name_or_word;
            const std::size_t at = text.find("\n" + key + ",");
            if (at == std::string::npos) {
                CHECK(false);  // no such key: the edit list is wrong
                continue;
            }
            std::size_t from = at + 2 + key.size();
            if (word) {
                from = text.find(',', from) + 1;
            }
            const std::size_t to = text.find(',', from);
            text.replace(from, to - from, value);
        }
        std::ofstream(root / name / "weapon.csv", std::ios::binary) << text;
        lib = std::make_unique<wp::WeaponLibrary>(root);
        std::error_code ec;
        fs::remove_all(root, ec);
    }
};

// A world with the munition system over a flat plane at height 0.
struct MunWorld {
    std::unique_ptr<sim::World> world;
    wd::Environment env;
    std::unique_ptr<wp::MunitionSystem> system;
    const wp::WeaponLibrary& lib;
    Site site;
    sim::EventBuffer events;
    sim::EventBuffer* sink = nullptr;  // set by listen()

    // From now on the system and spawn leave their events in `events`.
    void listen() {
        sink = &events;
        system->set_event_sink(sink);
    }

    explicit MunWorld(const wp::WeaponLibrary& l) : lib(l) {
        world = std::make_unique<sim::World>(21);
        sim::register_engine_components(world->ecs());
        wd::register_components(world->ecs());
        wp::register_components(world->ecs());
        system = std::make_unique<wp::MunitionSystem>(*world, env, lib);
    }

    sim::SimId spawn(std::uint16_t type, double height, const sim::Vec3& forward, double speed,
                     std::uint8_t side = 1) {
        wp::LaunchState ls;
        ls.ecef = site.at(height);
        ls.attitude = site.attitude(forward);
        ls.velocity = sim::normalized(forward) * speed;
        ls.launcher = sim::SimId{77};
        ls.side = side;
        return world->ecs().sim_id(wp::spawn_munition(*world, lib, type, ls, sink));
    }

    [[nodiscard]] bool alive(sim::SimId id) const {
        return world->ecs().alive(world->ecs().find(id));
    }
    template <typename T>
    [[nodiscard]] const T& get(sim::SimId id) const {
        return world->ecs().get<T>(world->ecs().find(id));
    }
    [[nodiscard]] const wp::MunitionBody& body(sim::SimId id) const {
        return get<wp::MunitionBody>(id);
    }
    void run(double seconds) {
        world->run_until(world->tick() + static_cast<sim::Tick>(seconds * sim::kBaseRateHz));
    }
    // Steps until the body is Dead; false if it is not within `max_s`.
    bool run_to_death(sim::SimId id, double max_s) {
        const sim::Tick end = world->tick() + static_cast<sim::Tick>(max_s * sim::kBaseRateHz);
        while (world->tick() < end) {
            world->step();
            if (body(id).phase == wp::phase::kDead) {
                return true;
            }
        }
        return false;
    }
};

std::uint16_t type_of(const wp::WeaponLibrary& lib, const char* name) {
    const auto t = lib.find(name);
    CHECK(t.has_value());
    return t.value_or(0);
}

}  // namespace

VIPER_TEST("munition system: a spawned test_round falls, hits the ground and is removed") {
    MunWorld w(library());
    const sim::SimId id = w.spawn(type_of(library(), "test_round"), 500.0, w.site.ned.north, 0.0);
    CHECK(w.body(id).phase == wp::phase::kCoast);  // it has no motor
    CHECK(w.run_to_death(id, 40.0));
    const wp::MunitionBody dead = w.body(id);
    CHECK(dead.end_reason == wp::end_reason::kGround);
    CHECK(dead.dead_tick + 1 == w.world->tick());
    // 500 m of free fall under 5 m/s of ejection takes about 10 s (drag
    // lengthens it a little).
    const double t = sim::seconds(dead.dead_tick);
    CHECK(t > 9.0 && t < 14.0);
    CHECK(w.env.height_above_ground(dead.s.ecef) < 0.0);
    // The Kinematics hold the end state and the wreck has no radar return.
    const wd::Kinematics end_kin = w.get<wd::Kinematics>(id);
    CHECK(end_kin.ecef == dead.s.ecef);
    CHECK(sim::norm(end_kin.velocity) > 50.0);
    CHECK(w.get<wd::Signature>(id).rcs[0] == 0.0);
    CHECK(end_kin.acceleration == sim::Vec3{});

    // The presentation window: visible and unchanged for one full second
    // after death, gone on the tick after that.
    w.world->run_until(dead.dead_tick + sim::kBaseRateHz);
    CHECK(w.alive(id));
    CHECK(w.body(id).phase == wp::phase::kDead);
    CHECK(w.get<wd::Kinematics>(id).ecef == end_kin.ecef);
    w.world->step();
    CHECK(!w.alive(id));
}

namespace {

// Spawns `codename` at `height` flying east, runs to `snap_s`, snapshots,
// flies on to the ground and past the removal; a second world loads the
// snapshot and must reach the same hashes at death and after removal.
void snapshot_round_trip(const char* codename, double height, double speed, double snap_s) {
    MunWorld a(library());
    const std::uint16_t type = type_of(library(), codename);
    const sim::SimId id = a.spawn(type, height, a.site.ned.east, speed);
    a.run(snap_s);
    CHECK(a.alive(id) && a.body(id).phase != wp::phase::kDead);
    {
        // No guidance yet leaves these zero and the rng untouched: give the
        // round trip something to carry.
        wp::MunitionBody& m = a.world->ecs().get<wp::MunitionBody>(a.world->ecs().find(id));
        m.s.accel_achieved = {1.5, -2.5, 3.5};
        (void)m.rng.next();
    }
    const std::vector<std::uint8_t> snap = sim::save_snapshot(*a.world);
    const wp::MunitionBody saved = a.body(id);
    CHECK(a.run_to_death(id, 120.0));
    const sim::Tick death = a.world->tick();
    const std::uint64_t hash_dead = a.world->state_hash();
    a.world->run_until(death + sim::Tick{2} * sim::kBaseRateHz);
    CHECK(!a.alive(id));
    const std::uint64_t hash_gone = a.world->state_hash();

    MunWorld b(library());
    CHECK(sim::load_snapshot(*b.world, snap).ok);
    CHECK(b.alive(id));
    // The point mass, the phase and the random stream cross the snapshot.
    const wp::MunitionBody& r = b.body(id);
    CHECK(r.type == saved.type && r.phase == saved.phase && r.side == saved.side);
    CHECK(r.launcher == saved.launcher);
    CHECK(r.s.ecef == saved.s.ecef && r.s.velocity == saved.s.velocity);
    CHECK(r.s.age == saved.s.age && r.s.mass == saved.s.mass);
    CHECK(saved.s.accel_achieved.x != 0.0);  // so the equality below bites
    CHECK(r.s.accel_achieved == saved.s.accel_achieved);
    CHECK(r.rng.state() == saved.rng.state() && r.rng.increment() == saved.rng.increment());
    CHECK(r.rng.state() != 0);
    CHECK(b.run_to_death(id, 120.0));
    CHECK(b.world->tick() == death);
    CHECK(b.world->state_hash() == hash_dead);
    b.world->run_until(death + sim::Tick{2} * sim::kBaseRateHz);
    CHECK(!b.alive(id));
    CHECK(b.world->state_hash() == hash_gone);
}

}  // namespace

VIPER_TEST("munition system: a snapshot mid-flight reaches the same hash at impact (test_round)") {
    snapshot_round_trip("test_round", 800.0, 150.0, 4.0);
}

VIPER_TEST("munition system: a snapshot mid-boost reaches the same hash at impact (kestrel)") {
    snapshot_round_trip("kestrel", 1500.0, 250.0, 2.0);
}

VIPER_TEST("munition system: dead_tick crosses a snapshot taken inside the Dead second") {
    MunWorld a(library());
    const sim::SimId id = a.spawn(type_of(library(), "test_round"), 300.0, a.site.ned.east, 50.0);
    CHECK(a.run_to_death(id, 60.0));
    const sim::Tick dead = a.body(id).dead_tick;
    a.world->run_until(a.world->tick() + 100);
    const std::vector<std::uint8_t> snap = sim::save_snapshot(*a.world);

    MunWorld b(library());
    CHECK(sim::load_snapshot(*b.world, snap).ok);
    CHECK(b.world->state_hash() == a.world->state_hash());
    CHECK(b.body(id).dead_tick == dead);
    for (MunWorld* w : {&a, &b}) {
        w->world->run_until(dead + sim::kBaseRateHz);
        CHECK(w->alive(id));
        w->world->step();
        CHECK(!w->alive(id));
    }
    CHECK(b.world->state_hash() == a.world->state_hash());
}

VIPER_TEST("munition system: the phase turns from Boost to Coast at burnout, heat while burning") {
    MunWorld w(library());
    const sim::SimId id = w.spawn(type_of(library(), "kestrel"), 6000.0, w.site.ned.east, 300.0);
    CHECK(w.body(id).phase == wp::phase::kBoost);
    CHECK(w.get<wd::Signature>(id).heat == wp::kBurningHeat);
    w.run(4.9);
    CHECK(w.body(id).phase == wp::phase::kBoost);
    CHECK(w.get<wd::Signature>(id).heat == wp::kBurningHeat);
    CHECK(w.body(id).s.age < 5.0);
    // The thrust speeds it up while it burns.
    CHECK(sim::norm(w.get<wd::Kinematics>(id).velocity) > 400.0);
    CHECK(sim::norm(w.get<wd::Kinematics>(id).acceleration) > 20.0);
    w.run(0.2);
    CHECK(w.body(id).phase == wp::phase::kCoast);
    CHECK(w.get<wd::Signature>(id).heat == 0.0);
    CHECK(w.body(id).end_reason == wp::end_reason::kNone);
    // Boost ends in the step in which the age reaches burn_time.
    MunWorld v(library());
    const sim::SimId vid = v.spawn(type_of(library(), "kestrel"), 6000.0, v.site.ned.east, 300.0);
    sim::Tick coast_tick = 0;
    while (v.body(vid).phase == wp::phase::kBoost && v.world->tick() < 4000) {
        v.world->step();
        coast_tick = v.world->tick();
    }
    CHECK(coast_tick == 2000);  // 5 s at 400 Hz
    CHECK(v.body(vid).s.age >= 5.0);
}

VIPER_TEST("munition system: signature at spawn, and a dead round is a wreck") {
    MunWorld w(library());
    const sim::SimId id = w.spawn(type_of(library(), "kestrel"), 3000.0, w.site.ned.east, 200.0, 2);
    const wd::Signature& sig = w.get<wd::Signature>(id);
    CHECK(sig.category == wd::category::kMunition);
    CHECK(sig.side == 2);
    CHECK(sig.heat == wp::kBurningHeat);
    CHECK(sig.rcs[0] == wp::kRcs && sig.rcs[1] == wp::kRcs && sig.rcs[2] == wp::kRcs);
    CHECK(w.body(id).side == 2 && w.body(id).launcher == sim::SimId{77});
    CHECK(w.body(id).s.mass == 90.0);
    CHECK(w.run_to_death(id, 120.0));
    CHECK(w.get<wd::Signature>(id).heat == 0.0);
    CHECK(w.get<wd::Signature>(id).rcs[1] == 0.0);
    CHECK(w.get<wd::Signature>(id).category == wd::category::kMunition);
}

VIPER_TEST("munition system: end reason Timeout at max_flight_time") {
    const Fixture f("short_life", {{"max_flight_time", "2"}});
    MunWorld w(*f.lib);
    // High up, so the ground is not what ends it.
    const sim::SimId id = w.spawn(0, 9000.0, w.site.ned.east, 200.0);
    CHECK(w.run_to_death(id, 10.0));
    CHECK(w.body(id).end_reason == wp::end_reason::kTimeout);
    // age > 2 s: the first step past the limit, 801 steps.
    CHECK(w.body(id).dead_tick == 800);
    CHECK(w.body(id).s.age > 2.0 && w.body(id).s.age < 2.01);
}

VIPER_TEST("munition system: end reason Slow below min_speed after burnout, not before") {
    // 300 m/s coasting at 9000 m: drag takes it under 290 m/s in a few seconds.
    const Fixture f("slow_round", {{"min_speed", "290"}});
    MunWorld w(*f.lib);
    const sim::SimId id = w.spawn(0, 9000.0, w.site.ned.east, 300.0);
    CHECK(w.run_to_death(id, 30.0));
    CHECK(w.body(id).end_reason == wp::end_reason::kSlow);
    CHECK(w.body(id).s.speed < 290.0 && w.body(id).s.speed > 280.0);
    CHECK(w.env.height_above_ground(w.body(id).s.ecef) > 1000.0);
    CHECK(w.body(id).s.age < 25.0);

    // A burning round below min_speed is not slow: the kestrel launched at
    // rest-ish speed (100 m/s) with min_speed 200 accelerates through it.
    MunWorld k(library());
    const sim::SimId kid = k.spawn(type_of(library(), "kestrel"), 6000.0, k.site.ned.east, 100.0);
    k.run(3.0);
    CHECK(k.body(kid).phase == wp::phase::kBoost);
    CHECK(k.body(kid).end_reason == wp::end_reason::kNone);

    // The burnout step: min_speed far above anything the kestrel reaches. It
    // lives through the whole burn (5 s = 2000 ticks) and dies Slow in the
    // first step that starts in Coast: tick 2000, not the Boost -> Coast
    // step at 1999.
    const Fixture hi("kestrel_slow", {{"min_speed", "5000"}}, false, "kestrel");
    MunWorld h(*hi.lib);
    const sim::SimId hid =
        h.spawn(type_of(*hi.lib, "kestrel_slow"), 6000.0, h.site.ned.east, 100.0);
    h.world->run_until(1999);
    CHECK(h.body(hid).phase == wp::phase::kBoost);
    h.world->step();  // the step at tick 1999
    CHECK(h.body(hid).phase == wp::phase::kCoast);
    CHECK(h.body(hid).end_reason == wp::end_reason::kNone);
    CHECK(h.run_to_death(hid, 10.0));
    CHECK(h.body(hid).end_reason == wp::end_reason::kSlow);
    // The pin depends on accumulated age: the step at tick 1999 is the
    // 2000th addition of 0.0025, which sums to 5.000000000000082 >= the
    // 5.0 s burn. Deterministic in IEEE doubles, but the pin is sensitive
    // to that accumulation.
    CHECK(h.body(hid).dead_tick == 2000);
}

VIPER_TEST("munition system: ground comes before timeout before slow in the plan's order") {
    // All three true in one step: below ground, past max_flight_time, slow.
    const Fixture f("all_three", {{"max_flight_time", "0.0001"}, {"min_speed", "1000"}});
    MunWorld w(*f.lib);
    const sim::SimId id = w.spawn(0, -50.0, w.site.ned.east, 0.0);
    w.world->step();
    CHECK(w.body(id).phase == wp::phase::kDead);
    CHECK(w.body(id).end_reason == wp::end_reason::kGround);
    // Timeout and slow with the ground clear: timeout wins.
    MunWorld v(*f.lib);
    const sim::SimId vid = v.spawn(0, 5000.0, v.site.ned.east, 0.0);
    v.world->step();
    CHECK(v.body(vid).end_reason == wp::end_reason::kTimeout);
}

VIPER_TEST("munition system: spawn velocity per launch kind, along the body axes") {
    // test_round ejects (5 m/s); the same file as a tube round at 7 m/s.
    const Fixture f("tube", {{"@launch", "ground_tube"}, {"eject_speed", "7"}}, true);
    const wp::WeaponLibrary& lib = *f.lib;
    const std::uint16_t tube = type_of(lib, "tube");
    CHECK(lib[tube].limits.launch == wp::LaunchKind::GroundTube);
    MunWorld w(lib);

    // A pitched attitude: forward 30 degrees above east, so body forward,
    // body down and local down are three different directions.
    const sim::Vec3 fwd = sim::normalized(w.site.ned.east * 0.866 - w.site.ned.down * 0.5);
    wp::LaunchState ls;
    ls.ecef = w.site.at(1000.0);
    ls.attitude = w.site.attitude(fwd);
    ls.velocity = {30.0, -20.0, 10.0};  // the carrier's
    ls.launcher = sim::SimId{9};
    const sim::Vec3 body_fwd = sim::rotate(ls.attitude, {1.0, 0.0, 0.0});
    const sim::Vec3 body_down = sim::rotate(ls.attitude, {0.0, 0.0, 1.0});
    CHECK(sim::norm(body_fwd - fwd) < 1e-12);
    CHECK(std::abs(sim::dot(body_down, fwd)) < 1e-12);
    CHECK(sim::dot(body_down, w.site.ned.down) > 0.8);

    const auto velocity_of = [&](std::uint16_t type) {
        const sim::Entity e = wp::spawn_munition(*w.world, lib, type, ls);
        return w.world->ecs().get<wp::MunitionBody>(e).s.velocity;
    };
    // Rail: the carrier's velocity, nothing added.
    CHECK(velocity_of(type_of(lib, "kestrel")) == ls.velocity);
    // Eject: plus eject_speed along body down.
    const sim::Vec3 ejected = velocity_of(type_of(lib, "test_round"));
    CHECK(sim::norm(ejected - (ls.velocity + body_down * 5.0)) < 1e-12);
    // GroundTube: plus eject_speed along body forward.
    const sim::Vec3 tubed = velocity_of(tube);
    CHECK(sim::norm(tubed - (ls.velocity + body_fwd * 7.0)) < 1e-12);

    // Kinematics start with the same velocity, the position and the launch
    // attitude; the type, the launcher and a per-munition stream are set.
    const sim::Entity e = wp::spawn_munition(*w.world, lib, tube, ls);
    const sim::SimId id = w.world->ecs().sim_id(e);
    CHECK(w.get<wd::Kinematics>(id).velocity == w.body(id).s.velocity);
    CHECK(w.get<wd::Kinematics>(id).ecef == ls.ecef);
    CHECK(w.get<wd::Kinematics>(id).attitude == ls.attitude);
    CHECK(w.body(id).type == tube && w.body(id).launcher == sim::SimId{9});
    const viper::core::Pcg32 expect = w.world->make_stream(id.value, wd::rng::kPurposeMunition);
    CHECK(w.body(id).rng.state() == expect.state());
    CHECK(w.body(id).rng.increment() == expect.increment());
    const sim::Entity e2 = wp::spawn_munition(*w.world, lib, tube, ls);
    CHECK(w.world->ecs().get<wp::MunitionBody>(e2).rng.increment() != expect.increment());
    // An unknown type is refused loudly.
    bool threw = false;
    try {
        (void)wp::spawn_munition(*w.world, lib, 99, ls);
    } catch (const std::out_of_range&) {
        threw = true;
    }
    CHECK(threw);
}

// W10b P4 (review 160 m5, decision 4): the Track inheritance needs a target,
// and a degenerate inherited axis falls back to the boresight. Direct
// spawn_munition cases — nothing else exercises these two branches, and the
// && at munition_system.cpp:274 plus the kMinSeekerAxis test are what they
// pin.
VIPER_TEST("munition system: the rail-seeker inheritance needs a target and a real axis") {
    MunWorld w(library());
    const std::uint16_t type = type_of(library(), "kestrel");

    // A: seeker_locked with no valid target. The Track is on a target, and
    // there is none to name, so the round launches in Search — changing the
    // && to a || would spawn a Track on nothing (and the inherited signal and
    // threshold would not ride along).
    wp::LaunchState ls;
    ls.ecef = w.site.at(1000.0);
    ls.attitude = w.site.attitude(w.site.ned.east);
    ls.velocity = w.site.ned.east * 100.0;
    ls.launcher = sim::SimId{77};
    ls.seeker_locked = true;
    ls.seeker_axis = w.site.ned.east;  // a real axis: the target is what is missing
    ls.seeker_signal = 5.0;
    ls.seeker_threshold = 1.0;
    const sim::Entity a = wp::spawn_munition(*w.world, library(), type, ls);
    const wp::MunitionSeeker& sa = w.world->ecs().get<wp::MunitionSeeker>(a);
    CHECK(sa.state == wp::seeker_state::kSearch);
    CHECK(!sa.target.valid());
    CHECK(!sa.intended.valid());                     // only a valid target is recorded as intended
    CHECK(sa.signal == 0.0 && sa.threshold == 0.0);  // the Search init, not the inheritance

    // B: a valid target with a degenerate (zero) axis. The Track launches on
    // the target and the axis falls back to the boresight — dropping the
    // kMinSeekerAxis branch would normalise a zero vector (0 * (1/0) is NaN).
    const sim::Entity tgt = w.world->ecs().create<wd::Kinematics, wd::Signature>();
    const sim::SimId tid = w.world->ecs().sim_id(tgt);
    wp::LaunchState ls2 = ls;
    ls2.target = tid;
    ls2.seeker_axis = sim::Vec3{};
    const sim::Entity b = wp::spawn_munition(*w.world, library(), type, ls2);
    const wp::MunitionSeeker& sb = w.world->ecs().get<wp::MunitionSeeker>(b);
    const sim::Vec3 boresight = sim::rotate(ls2.attitude, {1.0, 0.0, 0.0});
    CHECK(sb.state == wp::seeker_state::kTrack);
    CHECK(sb.target == tid);
    CHECK(sb.intended == tid);
    CHECK(sim::norm(sb.axis - boresight) < 1e-12);
    CHECK(sim::norm(sb.los - boresight) < 1e-12);
    CHECK(sb.signal == 5.0 && sb.threshold == 1.0);
    CHECK(sb.range == 0.0 && sb.closing == -1.0);
}

VIPER_TEST(
    "munition system: the attitude follows the velocity, belly down, through a vertical climb") {
    MunWorld w(library());
    // A kestrel straight up: down is no roll reference, the previous belly is.
    const sim::SimId id = w.spawn(type_of(library(), "kestrel"), 2000.0, w.site.ned.east, 100.0);
    {
        // Re-aim the spawn: velocity straight up, the nose a few degrees off
        // it, so the old belly is a usable roll reference.
        wp::MunitionBody& b = w.world->ecs().get<wp::MunitionBody>(w.world->ecs().find(id));
        b.s.velocity = -w.site.ned.down * 200.0;
        w.world->ecs().get<wd::Kinematics>(w.world->ecs().find(id)).attitude =
            w.site.attitude(-w.site.ned.down + w.site.ned.east * 0.05);
    }
    sim::Vec3 belly_before = sim::rotate(w.get<wd::Kinematics>(id).attitude, {0.0, 0.0, 1.0});
    for (int i = 0; i < 400; ++i) {
        w.world->step();
        const sim::Quat q = w.get<wd::Kinematics>(id).attitude;
        const sim::Vec3 nose = sim::rotate(q, {1.0, 0.0, 0.0});
        const sim::Vec3 belly = sim::rotate(q, {0.0, 0.0, 1.0});
        const sim::Vec3 v = sim::normalized(w.get<wd::Kinematics>(id).velocity);
        CHECK(std::abs(sim::dot(nose, v) - 1.0) < 1e-6);
        CHECK(std::abs(sim::dot(belly, nose)) < 1e-9);
        CHECK(std::abs(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z - 1.0) < 1e-9);
        // No roll flip tick to tick (the first tick also swings the 3 degrees
        // of the re-aim).
        CHECK(sim::dot(belly, belly_before) > (i == 0 ? 0.99 : 0.9999));
        belly_before = belly;
    }
    // A level flight: the belly is toward local down.
    MunWorld l(library());
    const sim::SimId lid =
        l.spawn(type_of(library(), "test_round"), 5000.0, l.site.ned.east, 200.0);
    l.world->step();
    const sim::Vec3 belly = sim::rotate(l.get<wd::Kinematics>(lid).attitude, {0.0, 0.0, 1.0});
    CHECK(sim::dot(belly, l.site.ned.down) > 0.99);

    // With no velocity the attitude is kept.
    wp::PointMass rest;
    const sim::Quat keep = l.site.attitude(l.site.ned.north);
    CHECK(wp::munition_attitude(rest, l.site.ned.down, keep) == keep);
}

VIPER_TEST("munition system: an Attached body is left alone") {
    MunWorld w(library());
    const sim::SimId id = w.spawn(type_of(library(), "kestrel"), 3000.0, w.site.ned.east, 200.0);
    w.world->ecs().get<wp::MunitionBody>(w.world->ecs().find(id)).phase = wp::phase::kAttached;
    const sim::Vec3 at = w.body(id).s.ecef;
    w.run(1.0);
    CHECK(w.body(id).s.ecef == at);
    CHECK(w.body(id).s.age == 0.0);
}

namespace {

// Steps to `tick`, draining after every step as the publisher does.
void run_draining(MunWorld& w, sim::Tick tick, std::vector<sim::PresentationEvent>& out) {
    while (w.world->tick() < tick) {
        w.world->step();
        const std::size_t before = out.size();
        w.events.drain(w.world->tick(), out);
        for (std::size_t i = before; i < out.size(); ++i) {
            CHECK(out[i].tick == w.world->tick());  // published on the tick it happened
        }
    }
}

std::vector<sim::PresentationEvent> of_kind(const std::vector<sim::PresentationEvent>& all,
                                            sim::EventKind k) {
    std::vector<sim::PresentationEvent> r;
    for (const auto& e : all) {
        if (e.kind == k) {
            r.push_back(e);
        }
    }
    return r;
}

}  // namespace

VIPER_TEST("munition events: Launch at spawn, Burnout at the Boost to Coast tick (kestrel)") {
    MunWorld w(library());
    w.listen();
    const std::uint16_t type = type_of(library(), "kestrel");
    const sim::SimId id = w.spawn(type, 6000.0, w.site.ned.east, 300.0, 2);
    // Spawned between steps: queued for the tick the next step publishes.
    CHECK(w.events.size() == 1);
    const wp::MunitionBody spawned = w.body(id);
    std::vector<sim::PresentationEvent> all;
    run_draining(w, 1, all);
    CHECK(all.size() == 1);
    CHECK(all[0].kind == sim::EventKind::Launch && all[0].tick == 1);
    CHECK(all[0].entity == id.value && all[0].source_kind == 100u + type);
    CHECK(all[0].ecef == spawned.s.ecef && all[0].velocity == spawned.s.velocity);
    CHECK(all[0].size == wp::kSize);

    run_draining(w, 1999, all);
    CHECK(all.size() == 1);  // nothing while it burns
    run_draining(w, 2000, all);
    CHECK(all.size() == 2);
    const sim::PresentationEvent& b = all[1];
    CHECK(b.kind == sim::EventKind::Burnout && b.tick == 2000 && b.entity == id.value);
    CHECK(w.body(id).phase == wp::phase::kCoast);
    // The state after the step that burned out, the one published as tick 2000.
    CHECK(b.ecef == w.body(id).s.ecef && b.velocity == w.body(id).s.velocity);
    CHECK(sim::norm(b.velocity) > 400.0 && b.size == wp::kSize);
    run_draining(w, 2400, all);
    CHECK(all.size() == 2);  // once
}

VIPER_TEST("munition events: GroundImpact and Destroyed at the death tick, nothing at removal") {
    MunWorld w(library());
    w.listen();
    const std::uint16_t type = type_of(library(), "test_round");
    const sim::SimId id = w.spawn(type, 300.0, w.site.ned.north, 0.0);
    std::vector<sim::PresentationEvent> all;
    while (w.body(id).phase != wp::phase::kDead &&
           w.world->tick() < sim::Tick{40} * sim::kBaseRateHz) {
        run_draining(w, w.world->tick() + 1, all);
    }
    const wp::MunitionBody dead = w.body(id);
    CHECK(dead.phase == wp::phase::kDead && dead.end_reason == wp::end_reason::kGround);
    // Launch, GroundImpact, Destroyed: no motor, no Burnout. The death step
    // ran at tick dead_tick and is published as dead_tick + 1.
    CHECK(all.size() == 3);
    const auto hit = of_kind(all, sim::EventKind::GroundImpact);
    CHECK(hit.size() == 1);
    // A regression that changes who ends the round must fail cleanly here,
    // not index an empty vector below.
    if (all.size() != 3 || hit.size() != 1) {
        return;
    }
    CHECK(hit[0].tick == dead.dead_tick + 1 && hit[0].entity == id.value);
    CHECK(hit[0].ecef == dead.s.ecef && hit[0].velocity == dead.s.velocity);
    CHECK(sim::norm(hit[0].velocity) > 50.0 && hit[0].source_kind == 100u + type);
    const auto gone = of_kind(all, sim::EventKind::Destroyed);
    CHECK(gone.size() == 1);
    if (gone.size() != 1) {
        return;
    }
    CHECK(gone[0].tick == dead.dead_tick + 1);
    CHECK(gone[0].ecef == dead.s.ecef && gone[0].velocity == dead.s.velocity);
    CHECK(gone[0].entity == id.value);
    // Same tick, kind order: GroundImpact (3) then Destroyed (4).
    CHECK(all[1].kind == sim::EventKind::GroundImpact && all[2].kind == sim::EventKind::Destroyed);

    // The Dead second and the removal after it: no event.
    run_draining(w, dead.dead_tick + sim::kBaseRateHz, all);
    CHECK(w.alive(id) && all.size() == 3);
    run_draining(w, dead.dead_tick + sim::kBaseRateHz + 1, all);
    CHECK(!w.alive(id) && all.size() == 3);
    run_draining(w, w.world->tick() + 800, all);
    CHECK(all.size() == 3);
}

VIPER_TEST("munition events: a timeout gives Destroyed at the death tick, no GroundImpact") {
    const Fixture f("short_life", {{"max_flight_time", "2"}});
    MunWorld w(*f.lib);
    w.listen();
    const sim::SimId id = w.spawn(0, 9000.0, w.site.ned.east, 200.0);
    std::vector<sim::PresentationEvent> all;
    // Not alive-and-flying at the death tick, and the entity outlives it by
    // the Dead second: Destroyed must not wait for the removal.
    while (w.body(id).phase != wp::phase::kDead &&
           w.world->tick() < sim::Tick{5} * sim::kBaseRateHz) {
        run_draining(w, w.world->tick() + 1, all);
    }
    const sim::Tick dead_tick = w.body(id).dead_tick;
    CHECK(w.body(id).end_reason == wp::end_reason::kTimeout);
    CHECK(w.alive(id));
    CHECK(all.size() == 2);
    CHECK(all[0].kind == sim::EventKind::Launch);
    CHECK(all[1].kind == sim::EventKind::Destroyed && all[1].tick == dead_tick + 1);
    run_draining(w, dead_tick + sim::kBaseRateHz + 5, all);
    CHECK(!w.alive(id) && all.size() == 2);
}

VIPER_TEST("munition events: several in one tick come out by entity, then kind") {
    MunWorld w(library());
    w.listen();
    const std::uint16_t type = type_of(library(), "test_round");
    // All three start under the ground: Launch at tick 1 and, in the first
    // step, GroundImpact and Destroyed, for each.
    const sim::SimId a = w.spawn(type, -50.0, w.site.ned.east, 0.0);
    const sim::SimId b = w.spawn(type, -60.0, w.site.ned.east, 0.0);
    const sim::SimId c = w.spawn(type, -70.0, w.site.ned.east, 0.0);
    CHECK(a.value < b.value && b.value < c.value);
    std::vector<sim::PresentationEvent> all;
    run_draining(w, 1, all);
    CHECK(all.size() == 9);
    const sim::SimId ids[3] = {a, b, c};
    // All three die in that step, so Destroyed is there too, by entity, then
    // kind.
    for (std::size_t i = 0; i < 3; ++i) {
        CHECK(all[3 * i].entity == ids[i].value && all[3 * i].kind == sim::EventKind::Launch);
        CHECK(all[3 * i + 1].entity == ids[i].value &&
              all[3 * i + 1].kind == sim::EventKind::GroundImpact);
        CHECK(all[3 * i + 2].entity == ids[i].value &&
              all[3 * i + 2].kind == sim::EventKind::Destroyed);
    }
}

VIPER_TEST("munition events: no listener, no events; listening does not change the sim state") {
    // The same flight twice, one with a sink: equal state hashes all along,
    // through the launch, the ground impact and the removal.
    MunWorld quiet(library());
    MunWorld loud(library());
    loud.listen();
    const std::uint16_t type = type_of(library(), "test_round");
    quiet.spawn(type, 200.0, quiet.site.ned.east, 20.0);
    loud.spawn(type, 200.0, loud.site.ned.east, 20.0);
    CHECK(quiet.world->state_hash() == loud.world->state_hash());
    // Mid-flight with the Launch event still pending in the buffer: the
    // snapshot must not see it.
    CHECK(sim::save_snapshot(*quiet.world) == sim::save_snapshot(*loud.world));
    std::vector<sim::PresentationEvent> all;
    bool all_equal = true;
    std::uint64_t events_seen = 0;
    while (loud.world->tick() < sim::Tick{20} * sim::kBaseRateHz) {
        quiet.world->step();
        run_draining(loud, loud.world->tick() + 1, all);
        events_seen = all.size();
        all_equal = all_equal && quiet.world->state_hash() == loud.world->state_hash();
    }
    CHECK(all_equal);
    CHECK(events_seen == 3);  // Launch, GroundImpact, Destroyed
    CHECK(quiet.events.size() == 0 && quiet.events.dropped() == 0);
    // Pushing or clearing events is not a state change either, and they are
    // not saved.
    const std::uint64_t h = loud.world->state_hash();
    loud.events.push({});
    CHECK(loud.world->state_hash() == h);
    // With an event pending in the buffer: still not a state change.
    CHECK(sim::save_snapshot(*quiet.world) == sim::save_snapshot(*loud.world));
    loud.events.clear();
    CHECK(loud.world->state_hash() == h);
}

VIPER_TEST("munition collect: poses in id order with burning and speed, wrecks included") {
    MunWorld w(library());
    const std::uint16_t kestrel_type = type_of(library(), "kestrel");
    const std::uint16_t round_type = type_of(library(), "test_round");
    const sim::SimId round = w.spawn(round_type, 2000.0, w.site.ned.east, 50.0);
    const sim::SimId kes = w.spawn(kestrel_type, 6000.0, w.site.ned.east, 300.0);
    const sim::SimId kes2 = w.spawn(kestrel_type, 6100.0, w.site.ned.east, 300.0);
    w.run(1.0);

    std::vector<sim::EntityPose> poses;
    poses.push_back({1, 1, {}, {}, {}, {}});  // an earlier collector's, left alone
    wp::collect_munitions(*w.world, poses);
    CHECK(poses.size() == 4);
    CHECK(poses[0].id == 1 && poses[0].visual.burning == 0.0 && poses[0].visual.speed == 0.0);
    CHECK(poses[1].id < poses[2].id && poses[2].id < poses[3].id);
    CHECK(poses[1].id == round.value && poses[2].id == kes.value && poses[3].id == kes2.value);
    CHECK(poses[1].kind == 100u + round_type && poses[2].kind == 100u + kestrel_type);
    // Pose fields are the Kinematics.
    const wd::Kinematics& kin = w.get<wd::Kinematics>(kes);
    CHECK(poses[2].ecef == kin.ecef && poses[2].velocity == kin.velocity &&
          poses[2].attitude == kin.attitude);
    // Burning: the kestrel's motor, not the dropped round. Speed: the airspeed
    // of the last step.
    CHECK(poses[1].visual.burning == 0.0 && poses[1].visual.speed == w.body(round).s.speed);
    CHECK(poses[2].visual.burning == 1.0 && poses[2].visual.speed == w.body(kes).s.speed);
    CHECK(poses[2].visual.speed > 300.0);

    // After burnout the flame is out; the speed stays.
    w.run(4.5);
    poses.clear();
    wp::collect_munitions(*w.world, poses);
    CHECK(w.body(kes).phase == wp::phase::kCoast);
    const auto it = std::find_if(poses.begin(), poses.end(),
                                 [&](const sim::EntityPose& p) { return p.id == kes.value; });
    CHECK(it != poses.end() && it->visual.burning == 0.0 && it->visual.speed > 400.0);

    // A wreck is listed for its second, with no speed and no flame, and is
    // gone with the entity.
    MunWorld d(library());
    const sim::SimId id = d.spawn(round_type, 100.0, d.site.ned.east, 0.0);
    CHECK(d.run_to_death(id, 20.0));
    poses.clear();
    wp::collect_munitions(*d.world, poses);
    CHECK(poses.size() == 1 && poses[0].id == id.value);
    CHECK(poses[0].visual.speed == 0.0 && poses[0].visual.burning == 0.0);
    CHECK(poses[0].velocity == d.body(id).s.velocity);  // the impact velocity stays
    d.world->run_until(d.body(id).dead_tick + sim::kBaseRateHz + 1);
    poses.clear();
    wp::collect_munitions(*d.world, poses);
    CHECK(poses.empty());
}

VIPER_TEST("munition collect: an Attached round is listed, not burning, speed 0") {
    MunWorld w(library());
    const sim::SimId id = w.spawn(type_of(library(), "kestrel"), 6000.0, w.site.ned.east, 300.0);
    w.world->ecs().get<wp::MunitionBody>(w.world->ecs().find(id)).phase = wp::phase::kAttached;
    w.run(0.1);
    std::vector<sim::EntityPose> poses;
    wp::collect_munitions(*w.world, poses);
    CHECK(poses.size() == 1 && poses[0].id == id.value);
    CHECK(poses[0].visual.burning == 0.0 && poses[0].visual.speed == 0.0);
}

// --- W08 P4: the MunitionDebug component (id 38) and its counters -----------

VIPER_TEST("munition debug: spawn gives every munition the debug component, zeroed") {
    MunWorld w(library());
    // Guided and unguided alike: the counters exist for every round (an
    // unguided round's stay at their defaults — it commands no g and has no
    // seeker to name a target or lose one).
    const sim::SimId round =
        w.spawn(type_of(library(), "test_round"), 500.0, w.site.ned.north, 0.0);
    const sim::SimId kes = w.spawn(type_of(library(), "kestrel"), 500.0, w.site.ned.north, 0.0);
    for (const sim::SimId id : {round, kes}) {
        CHECK(w.world->ecs().has<wp::MunitionDebug>(w.world->ecs().find(id)));
        const wp::MunitionDebug& d = w.get<wp::MunitionDebug>(id);
        CHECK(d.saturated_g_ticks == 0);
        CHECK(d.closing_seen == 0);
        CHECK(d.min_closing_speed == 0.0);
        CHECK(d.lock_loss_cause == 0);
    }
    // The unguided round flies: the counters stay zero, honestly.
    w.run(0.05);
    const wp::MunitionDebug& du = w.get<wp::MunitionDebug>(round);
    CHECK(du.saturated_g_ticks == 0);
    CHECK(du.closing_seen == 0 && du.min_closing_speed == 0.0);
    CHECK(du.lock_loss_cause == 0);
}

VIPER_TEST(
    "munition debug: the saturated-g counter increments exactly when the command asks for more "
    "g than the airframe has") {
    const Fixture f("dbg_sat", {{"@guidance", "pronav"}});
    const std::uint16_t type = type_of(*f.lib, "dbg_sat");
    MunWorld w(*f.lib);
    const sim::SimId id = w.spawn(type, 500.0, w.site.ned.north, 300.0);
    const sim::Entity e = w.world->ecs().find(id);
    // One tick: set the available g and the commanded acceleration (m/s^2),
    // step, and report the counter. The command is written by hand — this
    // world has no guidance system — and nothing overwrites it between
    // steps. The available g is read by the counter before step_body runs,
    // so it is the state the step starts from (the same place the guidance
    // system's own counter reads it).
    const auto tick_with = [&](double avail_g, double cmd_ms2) {
        w.world->ecs().get<wp::MunitionBody>(e).s.g_available = avail_g;
        w.world->ecs().get<wp::MunitionGuidance>(e).accel_command = sim::Vec3{cmd_ms2, 0.0, 0.0};
        w.world->step();
        return w.get<wp::MunitionDebug>(id).saturated_g_ticks;
    };

    // Tick 1: age 0 — the limit is the pre-first-step zero and the age gate
    // holds the count even for a 100 g command.
    CHECK(tick_with(0.0, 100.0 * fm::kG0) == 0);
    // Tick 2: 1.02 g commanded against 5 g available — wanted less than it
    // has: no count. In m/s^2 the command is 10 against the same 5, so a
    // unit mix-up counts here and fails the test.
    CHECK(tick_with(5.0, 10.0) == 0);
    // Tick 3: 1.02 g against 0.5 g available — wanted more: one tick.
    CHECK(tick_with(0.5, 10.0) == 1);
    // Tick 4: exactly at the limit — the same quotient the counter computes,
    // so "more than" is strict: no count.
    CHECK(tick_with(10.0 / fm::kG0, 10.0) == 1);
    // Tick 5: above the limit again: two ticks.
    CHECK(tick_with(1.0, 10.0) == 2);

    // The guidance component's own counter was never written (no guidance
    // system in this world): the debug counter is the munition system's, and
    // it moved on its own.
    CHECK(w.get<wp::MunitionGuidance>(id).saturated_ticks == 0);
}

VIPER_TEST("munition debug: the min closing speed tracks the smallest closing rate seen") {
    const Fixture f("dbg_close", {{"@guidance", "pronav"}});
    const std::uint16_t type = type_of(*f.lib, "dbg_close");
    MunWorld w(*f.lib);
    const sim::SimId id = w.spawn(type, 1000.0, w.site.ned.north, 300.0);
    const sim::Entity e = w.world->ecs().find(id);
    // The target the round was launched at: the seeker's intended (the
    // current target is unset — the fallback is the intended one).
    const sim::Entity target = w.world->ecs().create<wd::Kinematics>();
    wd::Kinematics& tk = w.world->ecs().get<wd::Kinematics>(target);
    tk.ecef = w.site.at(1000.0) + w.site.ned.north * 1000.0;
    tk.velocity = {};
    w.world->ecs().get<wp::MunitionSeeker>(e).intended = w.world->ecs().sim_id(target);

    // The closing rate the counter must see for a step that starts from
    // (mun_pos, mun_vel) against the target's current kinematics: the
    // definition re-derived, not the implementation reused.
    const auto closing_of = [&](const sim::Vec3& mun_pos, const sim::Vec3& mun_vel) {
        const sim::Vec3 rel = tk.ecef - mun_pos;
        const double range = sim::norm(rel);
        return -sim::dot(rel * (1.0 / range), tk.velocity - mun_vel);
    };

    // Step 1: the munition is at its spawn state; the target is 1000 m ahead
    // and stopped, so the round closes at about its own speed.
    const wp::PointMass s0 = w.body(id).s;
    w.world->step();
    CHECK(w.get<wp::MunitionDebug>(id).closing_seen == 1);
    CHECK(std::abs(w.get<wp::MunitionDebug>(id).min_closing_speed -
                   closing_of(s0.ecef, s0.velocity)) < 1e-9);
    CHECK(w.get<wp::MunitionDebug>(id).min_closing_speed > 250.0);  // closing, not receding

    // Step 2: the target now moves along the los with the round plus 100
    // m/s — receding at 100 m/s: the minimum takes the negative.
    const wp::PointMass s1 = w.body(id).s;
    tk.velocity = s1.velocity + sim::normalized(tk.ecef - s1.ecef) * 100.0;
    w.world->step();
    const double min2 = w.get<wp::MunitionDebug>(id).min_closing_speed;
    CHECK(std::abs(min2 - closing_of(s1.ecef, s1.velocity)) < 1e-9);
    CHECK(min2 < -90.0);

    // Step 3: closing again at 50 m/s — above the minimum: unchanged.
    const wp::PointMass s2 = w.body(id).s;
    tk.velocity = s2.velocity - sim::normalized(tk.ecef - s2.ecef) * 50.0;
    w.world->step();
    CHECK(w.get<wp::MunitionDebug>(id).min_closing_speed == min2);

    // Step 4: co-located — no direction, no closing rate: skipped, unchanged.
    const wp::PointMass s3 = w.body(id).s;
    tk.ecef = s3.ecef;
    tk.velocity = s3.velocity;
    w.world->step();
    CHECK(w.get<wp::MunitionDebug>(id).min_closing_speed == min2);

    // The target is gone: no closing rate to record, no crash.
    w.world->ecs().destroy(target);
    w.world->step();
    CHECK(w.get<wp::MunitionDebug>(id).min_closing_speed == min2);
}

VIPER_TEST("munition debug: the lock-loss cause mirrors the seeker's recorded cause") {
    const Fixture f("dbg_cause", {{"@guidance", "pronav"}});
    const std::uint16_t type = type_of(*f.lib, "dbg_cause");
    MunWorld w(*f.lib);
    const sim::SimId id = w.spawn(type, 1000.0, w.site.ned.north, 300.0);
    const sim::Entity e = w.world->ecs().find(id);
    wp::MunitionSeeker& sk = w.world->ecs().get<wp::MunitionSeeker>(e);
    // No loss yet: the cause is kNone, mirrored as kNone.
    CHECK(sk.loss_cause == wp::loss_cause::kNone);
    CHECK(w.get<wp::MunitionDebug>(id).lock_loss_cause == wp::loss_cause::kNone);
    // The seeker records why it lost the track; the mirror follows.
    sk.loss_cause = wp::loss_cause::kFov;
    w.world->step();
    CHECK(w.get<wp::MunitionDebug>(id).lock_loss_cause == wp::loss_cause::kFov);
    sk.loss_cause = wp::loss_cause::kMasked;
    w.world->step();
    CHECK(w.get<wp::MunitionDebug>(id).lock_loss_cause == wp::loss_cause::kMasked);
    // A re-acquisition clears the cause at the seeker (W13's re-acquisition;
    // W10's Off is terminal, so this is the component contract, not a flight
    // this world flies); the mirror follows it down.
    sk.state = wp::seeker_state::kTrack;
    sk.loss_cause = wp::loss_cause::kNone;
    w.world->step();
    CHECK(w.get<wp::MunitionDebug>(id).lock_loss_cause == wp::loss_cause::kNone);
}

VIPER_TEST("munition debug: the counters are sim state and survive a snapshot") {
    const Fixture f("dbg_snap", {{"@guidance", "pronav"}});
    const std::uint16_t type = type_of(*f.lib, "dbg_snap");
    MunWorld a(*f.lib);
    const sim::SimId id = a.spawn(type, 500.0, a.site.ned.north, 300.0);
    const sim::Entity e = a.world->ecs().find(id);
    // A target for the closing counter, and a hand-written command for the
    // saturation counter (this world has no guidance system). The fixture has
    // no lift and no motor, so g_available is zero and every tick after the
    // first saturates.
    const sim::Entity target = a.world->ecs().create<wd::Kinematics>();
    wd::Kinematics& tk = a.world->ecs().get<wd::Kinematics>(target);
    tk.ecef = a.site.at(500.0) + a.site.ned.north * 1000.0;
    tk.velocity = {};
    a.world->ecs().get<wp::MunitionSeeker>(e).intended = a.world->ecs().sim_id(target);
    a.world->ecs().get<wp::MunitionGuidance>(e).accel_command = a.site.ned.east * (10.0 * fm::kG0);
    a.run(10.0 / 400.0);  // ten ticks: nine saturate (the age gate holds tick 1)
    const wp::MunitionDebug da = a.get<wp::MunitionDebug>(id);
    CHECK(da.saturated_g_ticks == 9);
    CHECK(da.closing_seen == 1);
    CHECK(da.min_closing_speed > 0.0);

    const std::vector<std::uint8_t> snap = sim::save_snapshot(*a.world);
    MunWorld b(*f.lib);
    CHECK(sim::load_snapshot(*b.world, snap).ok);
    const wp::MunitionDebug db = b.get<wp::MunitionDebug>(id);
    CHECK(db.saturated_g_ticks == da.saturated_g_ticks);
    CHECK(db.closing_seen == da.closing_seen);
    CHECK(db.min_closing_speed == da.min_closing_speed);
    CHECK(db.lock_loss_cause == da.lock_loss_cause);

    // The loaded world flies on exactly like the original: the counters are
    // sim state, and so is the flight they ride along with.
    CHECK(a.run_to_death(id, 60.0));
    CHECK(b.run_to_death(id, 60.0));
    CHECK(a.body(id).dead_tick == b.body(id).dead_tick);
    CHECK(a.world->state_hash() == b.world->state_hash());
}

VIPER_TEST("munition debug: a munition without the component is left alone (an older save)") {
    MunWorld w(library());
    // A hand-built munition with the pre-W08-P4 component set: no
    // MunitionDebug. A munition of an older save loads exactly so — the
    // snapshot's entity mask carries no id 38 — and the system must skip the
    // counters for it and never create the component.
    const sim::Entity e =
        w.world->ecs().create<wp::MunitionBody, wp::MunitionFuze, wd::Kinematics, wd::Signature>();
    wp::MunitionBody& b = w.world->ecs().get<wp::MunitionBody>(e);
    b.type = type_of(library(), "test_round");
    b.phase = wp::phase::kCoast;
    b.s.ecef = w.site.at(500.0);
    b.s.velocity = w.site.ned.north * 100.0;
    b.s.mass = 100.0;
    b.rng = w.world->make_stream(w.world->ecs().sim_id(e).value, wd::rng::kPurposeMunition);
    w.world->ecs().get<wp::MunitionFuze>(e).launch_point = b.s.ecef;
    wd::Kinematics& kin = w.world->ecs().get<wd::Kinematics>(e);
    kin.ecef = b.s.ecef;
    kin.velocity = b.s.velocity;
    wd::Signature& sig = w.world->ecs().get<wd::Signature>(e);
    sig.category = wd::category::kMunition;
    sig.side = 1;

    w.world->step();
    CHECK(!w.world->ecs().has<wp::MunitionDebug>(e));  // the system never creates it
    // The flight itself steps as any munition's does — the counters are
    // telemetry, not dynamics.
    CHECK(b.s.age > 0.0);
    const sim::SimId id = w.world->ecs().sim_id(e);
    CHECK(w.run_to_death(id, 60.0));
    CHECK(w.body(id).end_reason == wp::end_reason::kGround);
    CHECK(!w.world->ecs().has<wp::MunitionDebug>(e));
}
