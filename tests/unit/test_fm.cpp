// M3 flight-model tests: data loading, ISA, and the acceptance manoeuvres
// of the Phase 1 plan, checked against TP-1538 and public anchors.
#include "../fm/pilot.hpp"
#include "test_harness.hpp"

#include <viper/fm/atmosphere.hpp>
#include <viper/fm/f16.hpp>
#include <viper/fm/f16_gear.hpp>
#include <viper/fm/table.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <limits>
#include <memory>
#include <span>

using namespace viper;
using namespace viper::fmtest;

namespace {

bool near(double a, double b, double tol) {
    return std::abs(a - b) <= tol;
}

struct Flight {
    fm::F16 jet{data_fm()};
    fm::Atmosphere atm{};
    fm::FlatTerrain ground{kNellisElevation};
    fm::Controls c{};
    fm::FlightData fd{};

    void sync() { fd = jet.flight_data(atm); }
    void step() {
        jet.step(c, ground, atm);
        fd = jet.flight_data(atm);
    }
    bool place_ok() {
        return jet.place_in_air(kNellisLat, kNellisLon, 3000.0, 0.0, 200.0, atm, 0.5);
    }
};

// Airspeed that trims at a given alpha (bisection on TAS).
double tas_for_alpha(Flight& f, double alt, double alpha, double fuel, double gamma = 0.0) {
    double lo = 50.0, hi = 350.0;
    for (int i = 0; i < 40; ++i) {
        const double mid = 0.5 * (lo + hi);
        const bool ok =
            f.jet.place_in_air(kNellisLat, kNellisLon, alt, 0.0, mid, f.atm, fuel, gamma);
        const double a = ok ? f.jet.flight_data(f.atm).alpha_deg : 99.0;
        (a > alpha ? lo : hi) = mid;
    }
    return 0.5 * (lo + hi);
}

}  // namespace

VIPER_TEST("fm: tables load and interpolate") {
    const auto cx = fm::load_table2(data_fm() / "tp1538" / "CX_dh0.csv");
    CHECK(cx.a.size() == 20 && cx.b.size() == 19);
    CHECK(cx(0.0, 0.0) == -0.0489);  // printed -.04890, TP-1538 p. 47
    const double mid = cx(2.5, 0.0);
    CHECK(near(mid, 0.5 * (cx(0.0, 0.0) + cx(5.0, 0.0)), 1e-15));
    CHECK(cx(-40.0, 0.0) == cx(-20.0, 0.0));  // clamped
    const auto c = fm::load_constants(data_fm() / "tp1538" / "table1_mass_geometry.csv");
    CHECK(fm::constant(c, "wing_area") == 27.87);
}

VIPER_TEST("fm: ISA") {
    const fm::Air sl = fm::isa(0.0);
    CHECK(near(sl.pressure, 101325.0, 1e-6) && near(sl.density, 1.225, 1e-3) &&
          near(sl.sound_speed, 340.294, 1e-2));
    const fm::Air trop = fm::isa(11019.1);  // geopotential 11 000 m
    CHECK(near(trop.temperature, 216.65, 1e-3) && near(trop.pressure, 22632.06, 1.0));
    const fm::Air h20 = fm::isa(20063.1);  // geopotential 20 000 m
    CHECK(near(h20.pressure, 5474.89, 1.0));
}

// The trim solver and the FLCS agree: a trimmed start flown stick-free
// keeps its alpha and stabilator (within 5 %) at sea-level speeds.
VIPER_TEST("fm: trimmed flight holds trim (sea level)") {
    for (double kcas : {200.0, 300.0, 400.0, 500.0}) {
        Flight f;
        f.atm = {};
        CHECK(f.jet.place_in_air(kNellisLat, kNellisLon, 300.0, 0.0, kcas * kKt, f.atm, 0.5));
        const double a0 = f.jet.flight_data(f.atm).alpha_deg;
        const double dh0 = f.jet.surfaces().dh;
        f.c.gear_down = false;
        f.c.throttle = f.jet.trim_throttle();
        for (int i = 0; i < 400 * 10; ++i) {
            f.step();
        }
        const double tol_a = std::max(0.05 * std::abs(a0), 0.1);
        const double tol_dh = std::max(0.05 * std::abs(dh0), 0.1);
        CHECK(near(f.fd.alpha_deg, a0, tol_a));
        CHECK(near(f.jet.surfaces().dh, dh0, tol_dh));
        CHECK(near(f.fd.nz, 1.0, 0.03));
        std::printf("  trim %3.0f KTAS: alpha %.2f -> %.2f, dh %.2f -> %.2f\n", kcas, a0,
                    f.fd.alpha_deg, dh0, f.jet.surfaces().dh);
    }
}

// TP-1538 figure 25 (printed p. 128): maximum roll rate in a 360 deg roll
// from 1 g flight at 9144 m, control system A, roll-control-limited curves.
// Reference: the mean of the SM = 0.02 and -0.04 curves read from the figure.
// Supersonic, where schedule F2 turns the angle-of-attack feedback around
// (the airframe is stable there): trimmed flight stays trimmed, and a stick
// pulse dies out.
// The gain schedules read from the thesis diagram against the values printed
// in table 7 of NASA CR-172354 (F-16A, sea level, Mach 0.6, 0.9 and 1.2).
VIPER_TEST("fm: gain schedules match NASA CR-172354 table 7") {
    const auto data = fm::F16Data::load(data_fm());
    const fm::F16FlcsData& k = *data->flcs;
    struct Row {
        double mach, f2, f3, f7, f8, f10;
    };
    const Row rows[] = {{0.6, 0.50, 0.728, 0.0934, 0.50, 0.25},
                        {0.9, 0.322, 0.3395, 0.5446, 0.50, 0.25},
                        {1.2, -0.536, 0.0835, 1.0, 0.50, 0.50}};
    const double ps = fm::isa(0.0, 0.0).pressure;
    for (const Row& r : rows) {
        const double m2 = r.mach * r.mach;
        // Impact pressure over static pressure: isentropic below Mach 1,
        // Rayleigh pitot formula above (computed by repeated products).
        double ratio = 0.0;
        if (r.mach <= 1.0) {
            const double b = 1.0 + 0.2 * m2;
            ratio = b * b * b * std::sqrt(b) - 1.0;
        } else {
            const double a = 1.2 * m2;
            const double c = 6.0 / (7.0 * m2 - 1.0);
            ratio = a * a * a * std::sqrt(a) * c * c * std::sqrt(c) - 1.0;
        }
        const double qc_psf = ratio * ps / 47.880259;
        CHECK(near(k.static_gain(ratio), r.f2, 0.02));
        CHECK(near(k.pitch_loop_gain(qc_psf), r.f3, 0.02));
        CHECK(near(k.turn_coordination(ratio), r.f7, 0.02));
        CHECK(near(k.yaw_gain(ratio), r.f8, 0.005));
        // F10: the table is the early F-16A (0.25, 0.50); the model flies
        // the later 0.294 and 0.370 (Kassan 1987, figure 3.4, N28).
        CHECK(near(k.roll_tail_ratio(ratio), r.mach < 1.0 ? 0.294 : 0.37, 0.005));
    }
}

VIPER_TEST("fm: trimmed flight with stores holds its speed") {
    Flight f;
    std::array<fm::Store, fm::kStations> stores{};
    stores[1] = stores[7] = fm::Store::kKestrel;
    stores[3] = stores[5] = fm::Store::kTank370;
    f.jet.set_loadout(stores);
    CHECK(f.jet.place_in_air(kNellisLat, kNellisLon, 6096.0, 0.0, 500.0 * kKt, f.atm, 0.5));
    f.sync();
    f.c.throttle = f.jet.trim_throttle();
    f.c.gear_down = false;
    for (int i = 0; i < 20 * 400; ++i) {
        f.c.pitch = pitch_for_altitude(f.fd, 6096.0);
        f.step();
    }
    CHECK(near(f.fd.tas / kKt, 500.0, 1.5));
}

VIPER_TEST("fm: trimmed flight holds trim (Mach 1.4)") {
    Flight f;
    const double tas = 1.4 * fm::isa(11000.0, 0.0).sound_speed;
    CHECK(f.jet.place_in_air(kNellisLat, kNellisLon, 11000.0, 0.0, tas, f.atm, 0.5));
    f.sync();
    f.c.gear_down = false;
    f.c.throttle = f.jet.trim_throttle();
    const double a0 = f.fd.alpha_deg;
    double worst = 0.0;
    for (int i = 0; i < 400 * 12; ++i) {
        f.c.pitch = (i >= 400 * 2 && i < 400 * 3) ? 0.3 : 0.0;
        f.step();
        if (i >= 400 * 8) {
            worst = std::max(worst, std::abs(f.fd.nz - 1.0));
        }
    }
    std::printf("  Mach 1.4 trim: alpha %.2f -> %.2f, nz error after the pulse %.3f\n", a0,
                f.fd.alpha_deg, worst);
    CHECK(worst < 0.1);
}

VIPER_TEST("fm: roll rate vs TP-1538 figure 25") {
    const double alphas[] = {10.0, 15.0, 20.0};
    const double ref[] = {162.0, 129.0, 113.0};
    for (int k = 0; k < 3; ++k) {
        Flight f;
        const double tas = tas_for_alpha(f, 9144.0, alphas[k], 0.5);
        CHECK(f.jet.place_in_air(kNellisLat, kNellisLon, 9144.0, 0.0, tas, f.atm, 0.5));
        f.jet.set_roll_feedforward(false);  // system A exactly as published:
        f.jet.set_roll_limit(false);        // no feed-forward, no F-16A/B roll limit,
        f.jet.set_digital_servos(false);    // first-order actuators,
        f.jet.set_roll_prefilter(false);    // 10 rad/s command filter
        f.c.gear_down = false;
        f.c.throttle = f.jet.trim_throttle();
        f.c.roll = 1.0;
        f.sync();
        double pmax = 0.0;
        for (int i = 0; i < 400 * 4; ++i) {
            f.step();
            pmax = std::max(pmax, f.fd.rates_dps.x);
        }
        std::printf("  alpha %.0f: max roll rate %.1f deg/s (TP-1538 fig. 25 about %.0f)\n",
                    alphas[k], pmax, ref[k]);
        CHECK(near(pmax, ref[k], 0.15 * ref[k]));
    }
}

// The servoactuator of the digital system against the polynomial form printed
// in the same drawing, 1/(1 + 0.077 s + ...): the area between a unit step
// and the response is the first-order coefficient, 0.077 s. A large step
// runs at the rate limit of the ram behind the software rate limit.
VIPER_TEST("fm: servoactuator matches Kassan 1987 figure 3.5") {
    const double dt = fm::F16::kStep;
    fm::Servo sv;
    sv.fast1 = fm::Tf1::lag(144.8, dt);
    sv.fast2 = fm::Tf2(0.0, 0.0, 71.4 * 71.4, 2.0 * 0.736 * 71.4, 71.4 * 71.4, dt);
    sv.ram.bandwidth = 20.2;
    sv.ram.rate = 60.0;
    sv.reset(0.0);
    double area = 0.0, peak = 0.0;
    for (int i = 0; i < 400 * 2; ++i) {
        const double y = sv.step(1.0, dt);
        area += (1.0 - y) * dt;
        peak = std::max(peak, y);
    }
    std::printf("  unit step: lag area %.4f s (drawing 0.077), peak %.4f\n", area, peak);
    CHECK(near(area, 0.077, 0.004));  // sampled at 400 Hz: about 2.5 ms short
    CHECK(peak < 1.001);
    CHECK(near(sv.pos(), 1.0, 1e-6));

    sv.software_rate = 70.0;
    sv.reset(0.0);
    double fastest = 0.0, prev = 0.0;
    for (int i = 0; i < 400; ++i) {
        const double y = sv.step(20.0, dt);
        fastest = std::max(fastest, (y - prev) / dt);
        prev = y;
    }
    std::printf("  20 deg step: fastest %.1f deg/s, %.2f deg after 1 s\n", fastest, prev);
    CHECK(near(fastest, 60.0, 1e-6));
    CHECK(near(prev, 20.0, 0.01));
}

// Full lateral stick: about 324 deg/s (the roll command limit of the F-16A/B,
// Dykhoff 1989), reached with the estimated roll feed-forward
// (data/fm/estimated/flcs_roll_feedforward.csv). Within 10% at medium and
// high altitude and speed.
VIPER_TEST("fm: full-stick roll rate") {
    struct Case {
        double alt, kt;
    };
    const Case cases[] = {{3000.0, 400.0}, {3000.0, 500.0}, {9144.0, 500.0}};
    for (const Case& k : cases) {
        Flight f;
        CHECK(f.jet.place_in_air(kNellisLat, kNellisLon, k.alt, 0.0, k.kt * kKt, f.atm, 0.5));
        f.c.gear_down = false;
        f.c.throttle = f.jet.trim_throttle();
        f.c.roll = 1.0;
        double pmax = 0.0;
        for (int i = 0; i < 400 * 3; ++i) {
            f.step();
            pmax = std::max(pmax, f.fd.rates_dps.x);
        }
        std::printf("  full-stick roll rate at %.0f KTAS, %.0f m: %.1f deg/s (target 324)\n", k.kt,
                    k.alt, pmax);
        CHECK(near(pmax, 324.0, 0.1 * 324.0));
    }
}

// Roll stop: with the non-linear command prefilter (2.5 rad/s for stick
// inputs away from neutral, 5 rad/s when the stick returns; Kassan 1987
// figure 3.4, Dykhoff 1989 section 2.2.2.2) the roll rate after releasing a
// full-stick roll is gone in under 3/4 s (Dykhoff 1989 section 3.5.1.3) and
// does not reverse. The 10 rad/s filter of NASA TP-1538 stops faster.
VIPER_TEST("fm: roll stop after stick release") {
    double t10[2] = {0.0, 0.0};
    for (int mode = 0; mode < 2; ++mode) {
        Flight f;
        CHECK(f.jet.place_in_air(kNellisLat, kNellisLon, 3000.0, 0.0, 400.0 * kKt, f.atm, 0.5));
        f.jet.set_roll_prefilter(mode == 1);
        f.c.gear_down = false;
        f.c.throttle = f.jet.trim_throttle();
        f.c.roll = 1.0;
        for (int i = 0; i < 400 * 2; ++i) {
            f.step();
        }
        const double p0 = f.fd.rates_dps.x;
        f.c.roll = 0.0;
        double p_min = p0;
        for (int i = 1; i <= 400 * 3; ++i) {
            f.step();
            p_min = std::min(p_min, f.fd.rates_dps.x);
            if (t10[mode] == 0.0 && f.fd.rates_dps.x < 0.1 * p0) {
                t10[mode] = i * fm::F16::kStep;
            }
        }
        std::printf("  %s: from %.0f deg/s to 10 %% in %.2f s, lowest rate %.1f deg/s\n",
                    mode == 1 ? "non-linear prefilter" : "TP-1538 filter", p0, t10[mode], p_min);
        CHECK(p0 > 250.0);
        CHECK(t10[mode] > 0.0 && t10[mode] < 0.75);
        if (mode == 1) {
            CHECK(p_min > -3.0);
        }
    }
    CHECK(t10[1] > t10[0] + 0.05);
}

// Engine tables from the cycle model (tools/fm_engine, DR-44): corrected
// thrust and fuel flow times the pressure ratio and the deck ratio, the
// effect of air temperature, and the fuel per unit thrust of an afterburning
// turbofan.
VIPER_TEST("fm: engine tables") {
    const auto data = std::make_shared<const fm::F16EngineData>(data_fm());
    fm::F16Engine e{data};
    e.reset(1.0);
    // Sea level, standard day: theta = delta = 1.
    const fm::Air sl = fm::isa(0.0);
    CHECK(near(e.thrust(0.0, 0.0), data->max(0.0, 1.0) * data->ratio_max(0.0, 0.0), 1e-6));
    CHECK(near(e.thrust(0.9, 0.0, sl), e.thrust(0.9, 0.0), 1e-9));
    // Any altitude: the table at that air temperature times the pressure ratio.
    const fm::Air hi = fm::isa(10000.0);
    const double theta = hi.temperature / fm::kSeaLevelTemperature;
    const double delta = hi.pressure / fm::kSeaLevelPressure;
    CHECK(near(e.thrust(1.55, 10000.0),
               data->max(1.55, theta) * delta * data->ratio_max(1.55, 10000.0), 1e-6));
    CHECK(near(e.fuel_flow(1.55, 10000.0),
               data->fuel_max(1.55, theta) * delta * data->ratio_max(1.55, 10000.0), 1e-9));
    // In the stratosphere (constant temperature) thrust follows air pressure.
    const double p_ratio = fm::isa(18000.0).pressure / fm::isa(16000.0).pressure;
    CHECK(near(e.thrust(1.2, 18000.0), p_ratio * e.thrust(1.2, 16000.0), 1e-6));
    // Fuel per unit thrust at sea level static, lb/(lbf h).
    const double lit = e.fuel_flow(0.0, 0.0) * 3600.0 * fm::kG0 / e.thrust(0.0, 0.0);
    e.reset(fm::F16Engine::kMilitaryThrottle);
    const double dry = e.fuel_flow(0.0, 0.0) * 3600.0 * fm::kG0 / e.thrust(0.0, 0.0);
    std::printf("  fuel per thrust at sea level static: %.3f dry, %.3f lit, lb/(lbf h)\n", dry,
                lit);
    CHECK(dry > 0.6 && dry < 0.9);
    CHECK(lit > 1.7 && lit < 2.2);
    // A hot day costs thrust, a cold day does not add any at sea level static
    // (the fan is already at its design corrected airflow; density adds none
    // because pressure is the same).
    const double std_day = e.thrust(0.3, 0.0);
    const double hot = e.thrust(0.3, 0.0, fm::isa(0.0, 30.0));
    const double cold = e.thrust(0.0, 0.0, fm::isa(0.0, -30.0));
    std::printf("  military thrust at sea level, Mach 0.3: %.0f N, at +30 K %.0f N (%.1f %%)\n",
                std_day, hot, 100.0 * (hot / std_day - 1.0));
    CHECK(hot < 0.95 * std_day && hot > 0.6 * std_day);
    CHECK(cold > 0.9 * e.thrust(0.0, 0.0) && cold < 1.25 * e.thrust(0.0, 0.0));
    // The afterburner always adds thrust, and thrust falls with air temperature
    // at full afterburner.
    for (int k = 0; k <= 25; ++k) {
        const double mach = 0.1 * k;
        for (int j = 0; j < 22; ++j) {
            const double th = 0.70 + 0.02 * j;
            CHECK(data->max(mach, th) > data->mil(mach, th));
        }
    }
}

// Sustained 9 g (+-0.3) in a level max-afterburner turn near corner speed,
// and the 25 deg alpha limit in 1 g.
VIPER_TEST("fm: sustained 9 g turn") {
    Flight f;
    CHECK(f.jet.place_in_air(kNellisLat, kNellisLon, 1500.0, 0.0, 285.0, f.atm, 0.5));
    f.sync();
    f.c.gear_down = false;
    f.c.throttle = 1.0;
    const double h0 = 1500.0;
    double nz_min = 99.0, nz_max = 0.0, v_start = 0.0;
    for (int i = 0; i < 400 * 25; ++i) {
        const double t = f.jet.time();
        const double bank =
            std::acos(std::min(1.0, 1.0 / std::max(f.fd.nz, 1.0))) +
            std::clamp(0.002 * (f.fd.altitude - h0) + 0.01 * f.fd.vertical_speed, -0.3, 0.3);
        f.c.roll = roll_to(f.fd, std::clamp(bank, 0.0, 1.5));
        f.c.pitch = t > 1.0 ? 1.0 : 0.0;
        f.step();
        if (t > 10.0) {
            if (v_start == 0.0) {
                v_start = f.fd.tas;
            }
            nz_min = std::min(nz_min, f.fd.nz);
            nz_max = std::max(nz_max, f.fd.nz);
        }
    }
    std::printf("  9 g turn: nz %.2f..%.2f over 15 s, TAS %.0f -> %.0f m/s, Mach %.2f\n", nz_min,
                nz_max, v_start, f.fd.tas, f.fd.mach);
    CHECK(nz_min > 8.7 && nz_max < 9.3);
    CHECK(f.fd.tas > 0.9 * v_start);  // sustained: no large energy bleed
}

VIPER_TEST("fm: alpha limit in 1 g deceleration") {
    // Alpha limit in 1 g flight of about 25 deg: with the limiter thresholds
    // of the F-16A/B diagram (15.8 and 20.7 deg; TP-1538 has 15.0 and 20.4)
    // full aft stick settles at 25.6 deg. The pilot holds altitude at idle
    // until the stick is fully aft.
    Flight f;
    CHECK(f.jet.place_in_air(kNellisLat, kNellisLon, 9144.0, 0.0, 160.0, f.atm, 0.5));
    f.sync();
    f.c.gear_down = false;
    f.c.throttle = 0.0;
    double amax = -99.0;
    for (int i = 0; i < 400 * 90; ++i) {
        // Hold altitude, then bring the stick smoothly to the aft stop.
        const double ramp = std::clamp((f.jet.time() - 40.0) / 20.0, 0.0, 1.0);
        f.c.pitch = std::max(pitch_for_altitude(f.fd, 9144.0), ramp);
        f.step();
        amax = std::max(amax, f.fd.alpha_deg);
    }
    std::printf("  1 g deceleration: max alpha %.2f deg, final %.1f m/s, stick %.2f\n", amax,
                f.fd.tas, f.c.pitch);
    CHECK(amax > 22.0);
    CHECK(amax <= 26.5);
}

// AFMAN 11-2F-16 V3: final approach on speed at 11 deg AoA. With a light
// landing weight the speed must be plausible for the jet (about 140-175 KCAS).
VIPER_TEST("fm: 11 deg approach") {
    for (double fuel : {0.15, 0.4}) {
        Flight f;
        const double tas = tas_for_alpha(f, 1000.0, 11.0, fuel, -3.0 / kDeg);
        CHECK(
            f.jet.place_in_air(kNellisLat, kNellisLon, 1000.0, 0.0, tas, f.atm, fuel, -3.0 / kDeg));
        f.sync();
        f.c.gear_down = true;
        // Fly the 3 deg path; the throttle flies the AoA (gear drag is not in the trim).
        double throttle = f.jet.trim_throttle() + 0.05;
        for (int i = 0; i < 400 * 40; ++i) {
            f.c.pitch = pitch_for_gamma(f.fd, -3.0 / kDeg);
            throttle =
                std::clamp(throttle + 0.02 * (f.fd.alpha_deg - 11.0) * fm::F16::kStep, 0.0, 0.77);
            f.c.throttle = std::clamp(throttle + 0.05 * (f.fd.alpha_deg - 11.0), 0.0, 0.77);
            f.step();
        }
        const double kcas = f.fd.cas / kKt;
        std::printf("  approach, %.0f kg: %.1f KCAS at alpha %.1f, gear %.1f\n", f.fd.mass, kcas,
                    f.fd.alpha_deg, f.jet.gear_position());
        CHECK(kcas > 135.0 && kcas < 180.0);
        CHECK(f.fd.alpha_deg > 9.0 && f.fd.alpha_deg < 13.5);
        // Public anchor: USAF accident report, Dayton 2017 (F-16D Block 52,
        // 22,288 lb = 10,110 kg): computed approach speed 150 KCAS on the
        // 11 deg on-speed AoA (AFMAN 11-2F-16 V3). Scaled to that weight.
        const double kcas_10110 = kcas * std::sqrt(10110.0 / f.fd.mass);
        std::printf("  approach scaled to 10,110 kg: %.1f KCAS (report: 150)\n", kcas_10110);
        CHECK(std::abs(kcas_10110 - 150.0) < 8.0);
    }
}

// Take-off from Nellis in full afterburner, rotating at 150 KCAS.
VIPER_TEST("fm: afterburner take-off") {
    Flight f;
    f.jet.place_on_ground(kNellisLat, kNellisLon, kRunwayHeading, f.ground, 0.0, 1.0);
    f.fd = f.jet.flight_data(f.atm);
    CHECK(f.fd.weight_on_wheels);
    CHECK(std::abs(f.fd.pitch * kDeg) < 1.0);
    const auto p0 = f.jet.state().position;
    f.c.throttle = 1.0;
    double liftoff_kcas = 0.0, liftoff_dist = 0.0, max_pitch_on_ground = -99.0, heading_dev = 0.0;
    for (int i = 0; i < 400 * 40 && f.fd.altitude < kNellisElevation + 150.0; ++i) {
        if (f.fd.cas > 150.0 * kKt) {
            const double want = 12.0 / kDeg;  // rotate to 12 deg pitch and hold
            f.c.pitch = std::clamp(4.0 * (want - f.fd.pitch) - 0.03 * f.fd.rates_dps.y, -0.2, 1.0);
        }
        f.c.yaw = std::clamp(-3.0 * wrap_pi(f.fd.heading - kRunwayHeading), -1.0, 1.0);
        f.step();
        if (f.fd.weight_on_wheels) {
            max_pitch_on_ground = std::max(max_pitch_on_ground, f.fd.pitch * kDeg);
        }
        heading_dev =
            std::max(heading_dev, std::abs(wrap_pi(f.fd.heading - kRunwayHeading)) * kDeg);
        if (liftoff_kcas == 0.0 && !f.fd.weight_on_wheels && f.jet.time() > 5.0) {
            liftoff_kcas = f.fd.cas / kKt;
            liftoff_dist = sim::norm(f.jet.state().position - p0);
        }
    }
    std::printf(
        "  take-off: lift-off %.0f KCAS after %.0f m, max pitch on ground %.1f deg, heading error "
        "%.2f deg\n",
        liftoff_kcas, liftoff_dist, max_pitch_on_ground, heading_dev);
    CHECK(liftoff_kcas > 150.0 && liftoff_kcas < 200.0);
    CHECK(liftoff_dist > 300.0 && liftoff_dist < 900.0);
    CHECK(max_pitch_on_ground < 14.0);  // no tail strike
    CHECK(heading_dev < 2.0);
    CHECK(f.fd.altitude > kNellisElevation + 100.0);
}

// Slow-flight gains of the F-16A/B (Dykhoff 1989, data/fm/dykhoff1989): with
// the gear handle down the stick commands pitch rate below 10 deg angle of
// attack, so neutral stick holds the attitude.
VIPER_TEST("fm: gear-down law holds the attitude and drops the flaps") {
    Flight f;
    CHECK(f.jet.place_in_air(kNellisLat, kNellisLon, 1500.0, 0.0, 100.0, f.atm, 0.3));
    f.sync();
    f.c.gear_down = true;
    f.c.throttle = f.jet.trim_throttle() + 0.1;
    for (int i = 0; i < 400 * 3; ++i) {
        f.step();
    }
    // Flap command rate 5 deg/s: on the way after 3 s, down after 30 s (the
    // gains fade over an 8 s lag).
    CHECK(f.jet.surfaces().dtef > 12.0 && f.jet.surfaces().dtef < 16.0);
    for (int i = 0; i < 400 * 27; ++i) {
        f.c.pitch = pitch_for_gamma(f.fd, 0.0);
        f.step();
    }
    CHECK(std::abs(f.jet.surfaces().dtef - 20.0) < 1e-3);
    CHECK(f.fd.alpha_deg < 9.0);
    // A one-second pull, then neutral stick: the nose stops and stays.
    for (int i = 0; i < 400; ++i) {
        f.c.pitch = 0.4;  // 10 lb of the 25 lb full stick: 2.26 g of command = 4.5 deg/s
        f.step();
    }
    const double q_pull = f.fd.rates_dps.y;
    for (int i = 0; i < 400; ++i) {
        f.c.pitch = 0.0;
        f.step();
    }
    const double pitch_1s = f.fd.pitch * kDeg;
    for (int i = 0; i < 400 * 2; ++i) {
        f.step();
    }
    std::printf("  gear-down: pull %.1f deg/s, pitch %.1f -> %.1f deg 2 s after release\n", q_pull,
                pitch_1s, f.fd.pitch * kDeg);
    CHECK(near(q_pull, 4.5, 0.8));
    CHECK(std::abs(f.fd.rates_dps.y) < 0.3);
    CHECK(std::abs(f.fd.pitch * kDeg - pitch_1s) < 0.5);
}

// Dykhoff 1989, printed pages 39-40 (flight test, gear down): trimmed at
// 135 KIAS / 11 deg angle of attack, it took 14 lb of aft stick to hold
// 110 KIAS / 18 deg. Above 10 deg the law feeds back angle of attack.
VIPER_TEST("fm: gear-down stick force at 18 deg angle of attack") {
    // Stick force for a pitch command in g units, published gradient (lb).
    auto force_for = [](double g) {
        const double a = std::abs(g);
        const double lb = a < 0.4427 ? 1.75 + 9.6 * a : 6.0 + (a - 0.4427) * (g > 0 ? 2.2 : 2.8);
        return g >= 0.0 ? lb : -lb;
    };
    double force_lb[2] = {};
    const double alphas[2] = {11.0, 18.0};
    for (int k = 0; k < 2; ++k) {
        Flight f;
        const double tas = tas_for_alpha(f, 2700.0, alphas[k], 0.3);
        CHECK(f.jet.place_in_air(kNellisLat, kNellisLon, 2700.0, 0.0, tas, f.atm, 0.3));
        f.sync();
        f.c.gear_down = true;
        f.c.throttle = f.jet.trim_throttle() + 0.1;
        // Hold the angle of attack with the stick at a fixed throttle: a
        // pitch command with an integral, because the law needs a held force
        // above 10 deg. The path is left alone and swings slowly (phugoid),
        // so the force is the mean of the last 60 s.
        double held = 0.0, sum = 0.0, alpha_sum = 0.0;
        const int n = 400 * 150, n_mean = 400 * 60;
        for (int i = 0; i < n; ++i) {
            const double err = alphas[k] - f.fd.alpha_deg;
            held = std::clamp(held + 0.3 * err * fm::F16::kStep, -2.0, 8.0);
            // Full stick is the force for maximum command: 25 lb aft, 17 lb forward.
            const double lb = std::clamp(force_for(held + 0.6 * err), -17.0, 25.0);
            f.c.pitch = lb >= 0.0 ? lb / 25.0 : lb / 17.0;
            f.step();
            if (i >= n - n_mean) {
                sum += lb;
                alpha_sum += f.fd.alpha_deg;
            }
        }
        force_lb[k] = sum / n_mean;
        std::printf("  gear down, alpha %.1f at about %.0f KCAS: %.1f lb aft stick\n",
                    alpha_sum / n_mean, f.fd.cas / kKt, force_lb[k]);
        CHECK(near(alpha_sum / n_mean, alphas[k], 0.5));
    }
    // The test pilot had trimmed the 11 deg force away (about 0.1 g of trim,
    // 1 lb on the 9.6 lb/g part of the gradient).
    CHECK(std::abs(force_lb[0]) < 4.0);
    CHECK(near(force_lb[1], 14.0, 3.0));
}

// Flap schedules of Dykhoff 1989: trailing-edge flaps 20 deg below 240 KCAS
// with the gear handle down, none at 370 KCAS, linear in impact pressure
// between; 2 deg up above Mach 1.05; leading-edge flap limit -2 deg above
// 15,000 ft; the two-part leading-edge flap schedule of figure 7.
VIPER_TEST("fm: flap schedules") {
    const fm::F16Flcs flcs(data_fm(), fm::F16::kStep);
    const double ps = 101325.0;
    auto qbar_at_kcas = [&](double kcas) {
        const double m = kcas * kKt / 340.294;
        return 0.7 * ps * m * m;
    };
    CHECK(near(flcs.tef_command(qbar_at_kcas(150.0), ps, true), 20.0, 1e-9));
    CHECK(near(flcs.tef_command(qbar_at_kcas(240.0), ps, true), 20.0, 0.15));
    CHECK(near(flcs.tef_command(qbar_at_kcas(305.0), ps, true), 11.3, 0.5));
    CHECK(near(flcs.tef_command(qbar_at_kcas(370.0), ps, true), 0.0, 0.15));
    CHECK(flcs.tef_command(qbar_at_kcas(240.0), ps, false) == 0.0);
    CHECK(flcs.tef_command(0.7 * ps * 0.9 * 0.9, ps, false) == 0.0);
    CHECK(near(flcs.tef_command(0.7 * ps * 1.0 * 1.0, ps, false), -1.0, 0.1));
    CHECK(near(flcs.tef_command(0.7 * ps * 1.2 * 1.2, ps, false), -2.0, 1e-9));
    CHECK(flcs.lef_min(101325.0) == 0.0);
    CHECK(near(flcs.lef_min(fm::isa(3810.0, 0.0).pressure), -1.0, 0.05));  // 12,500 ft
    CHECK(flcs.lef_min(fm::isa(6000.0, 0.0).pressure) == -2.0);
    // Leading-edge flap schedule, figure 7: part 1 on its Mach 0.8 line at
    // 22,000 ft, the steeper part 2 at sea level and low speed, 25 deg at
    // most, and -2 deg fixed above 20,000 ft at Mach 1 or more.
    const double ps22 = fm::isa(22000.0 * 0.3048, 0.0).pressure;
    CHECK(near(flcs.lef_steady(10.0, 0.7 * ps22 * 0.64, ps22), 1.38 * (10.0 - 3.44), 0.05));
    CHECK(near(flcs.lef_steady(10.0, 0.7 * ps * 0.04, ps), 2.52 * (10.0 - 2.51), 0.05));
    CHECK(near(flcs.lef_steady(6.0, 0.7 * ps * 0.36, ps), 2.52 * (6.0 - 2.51), 0.05));
    CHECK(flcs.lef_steady(20.0, 0.7 * ps * 0.04, ps) == 25.0);
    CHECK(flcs.lef_steady(1.0, 0.7 * ps * 0.64, ps) == 0.0);
    const double ps25 = fm::isa(25000.0 * 0.3048, 0.0).pressure;
    CHECK(flcs.lef_steady(12.0, 0.7 * ps25 * 1.21, ps25) == -2.0);
    CHECK(flcs.lef_steady(12.0, 0.7 * ps25 * 0.81, ps25) > 5.0);
}

// Roll command limit, flaperon limits and pedal fade of the F-16A/B
// (Dykhoff 1989): 324 deg/s with cruise gains, less at low impact pressure,
// above 15 deg angle of attack and with the tail trailing edge down, never
// under 80 deg/s; 167 deg/s with the gear handle down. With the flaps at 20
// deg only the up-going flaperon answers a roll command. The pedals lose
// their authority between 14 and 26 deg angle of attack.
VIPER_TEST("fm: roll command limit, flaperons, pedal fade") {
    fm::F16Flcs flcs(data_fm(), fm::F16::kStep);
    const double psf = 47.88025898;
    CHECK(near(flcs.roll_limit(400.0 * psf, 2.0, -1.0, false), 324.0, 1e-9));
    CHECK(near(flcs.roll_limit(119.3 * psf, 2.0, -1.0, false), 324.0 - 55.0, 1e-6));
    CHECK(near(flcs.roll_limit(400.0 * psf, 20.0, -1.0, false), 324.0 - 20.0, 1e-9));
    CHECK(near(flcs.roll_limit(400.0 * psf, 2.0, 9.2, false), 324.0 - 20.0, 1e-9));
    CHECK(near(flcs.roll_limit(0.0, 30.0, 25.0, false), 80.0, 1e-9));
    CHECK(near(flcs.roll_limit(0.0, 30.0, 25.0, true), 167.0, 1e-9));

    // Gear down at 150 KCAS: flaps at 20 deg. Digital mixer (Kassan 1987
    // figure 3.5): what the down-going flaperon cannot give is taken from
    // the other side, so full roll stick keeps the full difference. F-16A/B
    // mixer: only the up-going flaperon moves.
    fm::FlcsSensors s;
    s.alpha_deg = 8.0;
    s.qbar = 0.7 * s.ps * 0.227 * 0.227;
    flcs.reset(s, -2.0, true);
    fm::FlcsPilot in;
    in.gear_handle_down = true;
    in.roll_force = fm::F16Flcs::kRollForce;
    fm::Surfaces out;
    for (int i = 0; i < 400; ++i) {
        out = flcs.step(in, s);
    }
    std::printf("  gear down, full roll stick: roll %.2f, flap %.2f deg\n", out.da, out.dtef);
    CHECK(near(out.dtef - out.da, 20.0, 1e-9) || near(out.dtef + out.da, 20.0, 1e-9));
    CHECK(near(std::abs(out.da), 0.5 * (20.0 + 21.5), 0.01));

    fm::F16Flcs old(data_fm(), fm::F16::kStep);
    old.set_digital_servos(false);
    old.reset(s, -2.0, true);
    for (int i = 0; i < 400; ++i) {
        out = old.step(in, s);
    }
    std::printf("  the same without the crossover: roll %.2f, flap %.2f deg\n", out.da, out.dtef);
    CHECK(near(out.dtef - out.da, 20.0, 1e-9) || near(out.dtef + out.da, 20.0, 1e-9));
    CHECK(std::abs(out.da) > 5.0);
    CHECK(std::abs(out.da) <= 0.5 * 21.5 + 1e-9);

    // Pedal authority against the angle of attack, roll stick centred.
    const auto rudder = [&](double alpha) {
        fm::F16Flcs y(data_fm(), fm::F16::kStep);
        fm::FlcsSensors t;
        t.alpha_deg = alpha;
        t.qbar = 0.7 * t.ps * 0.3 * 0.3;
        y.reset(t, 0.0, false);
        fm::FlcsPilot p;
        p.pedal_force = fm::F16Flcs::kPedalForce;
        double dr = 0.0;
        for (int i = 0; i < 800; ++i) {
            dr = y.step(p, t).dr;
        }
        return std::abs(dr);
    };
    CHECK(near(rudder(10.0), 30.0, 1e-6));
    CHECK(near(rudder(20.0), 15.0, 0.1));
    CHECK(near(rudder(26.0), 0.0, 1e-6));
}

// External stores (data/fm/stores): weight, fuel, inertia and balance.
VIPER_TEST("fm: stores add weight, fuel and inertia") {
    using fm::Store;
    const auto data = fm::F16Data::load(data_fm());
    const fm::F16Geometry& geo = data->aero->geometry();
    const fm::MassProperties clean = fm::mass_properties(data->mass, geo, data->mass.fuel_max);

    // Two tip MERLIN, two KESTREL on stations 2 and 8, tanks on 4 and 6.
    fm::F16 jet(data);
    jet.set_loadout({Store::kMerlin, Store::kKestrel, Store::kNone, Store::kTank370, Store::kNone,
                     Store::kTank370, Store::kNone, Store::kKestrel, Store::kMerlin});
    const fm::MassProperties m =
        fm::mass_properties(data->mass, geo, data->mass.fuel_max, data->stores, jet.stores());
    const double lb = 0.45359237;
    const double added = 2.0 * (data->stores[Store::kKestrel].mass +
                                data->stores[Store::kMerlin].mass + 2400.0 * lb) +
                         2.0 * data->stores[Store::kTank370].mass;
    CHECK(near(m.m - clean.m, added, 0.5));
    CHECK(near(jet.stores().fuel_total(), 4800.0 * lb, 0.5));
    CHECK(std::abs(m.cg_right) < 1e-12);
    CHECK(near(m.xcg, clean.xcg, 1e-9));  // stores sit at the reference point (assumption)
    // Roll inertia: at least the tip missiles at BL 183.35 in.
    const double y_tip = 183.35 * 0.0254;
    CHECK(m.ixx > clean.ixx + 2.0 * data->stores[Store::kMerlin].mass * y_tip * y_tip);
    CHECK(m.izz > clean.izz + 2.0 * data->stores[Store::kMerlin].mass * y_tip * y_tip);
    std::printf("  loaded: %.0f kg (clean %.0f), Ixx %.0f (clean %.0f), Izz %.0f (clean %.0f)\n",
                m.m, clean.m, m.ixx, clean.ixx, m.izz, clean.izz);

    // No stores: bit for bit the clean airplane.
    fm::F16 bare(data);
    const fm::MassProperties same =
        fm::mass_properties(data->mass, geo, data->mass.fuel_max, data->stores, bare.stores());
    CHECK(same.m == clean.m && same.ixx == clean.ixx && same.iyy == clean.iyy);

    // The engine drinks from the external tanks first.
    Flight f;
    f.jet.set_loadout({Store::kNone, Store::kNone, Store::kNone, Store::kTank370, Store::kNone,
                       Store::kTank370, Store::kNone, Store::kNone, Store::kNone},
                      0.01);
    CHECK(f.jet.place_in_air(kNellisLat, kNellisLon, 3000.0, 0.0, 200.0, f.atm, 0.5));
    f.sync();
    const double internal0 = f.fd.fuel;
    f.c.gear_down = false;
    f.c.throttle = f.jet.trim_throttle();
    for (int i = 0; i < 400 * 5; ++i) {
        f.step();
    }
    CHECK(f.fd.fuel == internal0);
    CHECK(f.fd.fuel_external > 0.0 && f.fd.fuel_external < 0.02 * 4800.0 * lb);
    for (int i = 0; i < 400 * 60 && f.fd.fuel_external > 0.0; ++i) {
        f.step();
    }
    CHECK(f.fd.fuel_external == 0.0);
    f.step();
    CHECK(f.fd.fuel < internal0);

    // Saved and restored with the load.
    std::array<double, fm::F16::kMaxStateSize> buf{};
    const std::size_t n = jet.save_state(buf);
    fm::F16 copy(data);
    CHECK(copy.load_state(std::span<const double>(buf.data(), n)));
    CHECK(copy.stores().store[3] == Store::kTank370);
    CHECK(copy.stores().fuel[5] == jet.stores().fuel[5]);
}

// W06: where a store is when it leaves, and how fast.
VIPER_TEST("fm: station_state gives the station's ECEF position and velocity") {
    using fm::Store;
    Flight f;
    // One missile on the left tip: the CG moves left of the plane of symmetry.
    f.jet.set_loadout({Store::kMerlin, Store::kNone, Store::kNone, Store::kNone, Store::kNone,
                       Store::kNone, Store::kNone, Store::kNone, Store::kNone});
    CHECK(f.place_ok());
    f.c.gear_down = false;
    f.c.throttle = f.jet.trim_throttle();
    f.c.roll = 1.0;  // a roll rate, so the rotation term is not zero
    for (int i = 0; i < 400; ++i) {
        f.step();
    }
    const fm::BodyState& s = f.jet.state();
    const auto& data = f.jet.data();
    const fm::MassProperties m = fm::mass_properties(data.mass, data.aero->geometry(), f.jet.fuel(),
                                                     data.stores, f.jet.stores());
    CHECK(m.cg_right < -0.01);  // the CG is left of the plane of symmetry

    // Hand calculation. Arm from the CG, body axes: the station is at
    // (x, y, z) from the reference point, the reference point is cg_aft ahead of
    // the CG and cg_right to its left, so r = (x + cg_aft, y - cg_right, z).
    const auto& p = data.stores.station[0];
    const sim::Vec3 r{p.x + m.cg_aft, p.y - m.cg_right, p.z};
    // Rates relative to the Earth: the body rates minus the Earth's, in body axes.
    const sim::Vec3 omega_earth_body =
        sim::rotate(sim::conjugate(s.attitude), sim::Vec3{0.0, 0.0, 7.292115e-5});
    const sim::Vec3 w = s.omega - omega_earth_body;
    CHECK(std::abs(w.x) > 0.1);  // rolling
    const sim::Vec3 want_pos = s.position + sim::rotate(s.attitude, r);
    const sim::Vec3 want_vel = s.velocity + sim::rotate(s.attitude, sim::cross(w, r));
    const fm::F16::StationState at = f.jet.station_state(0);
    CHECK(sim::norm(at.position - want_pos) < 1e-9);
    CHECK(sim::norm(at.velocity - want_vel) < 1e-9);
    // Rolling right (w.x > 0): the left tip (y < 0) goes up, z < 0 in body
    // axes: velocity_z = w.x * y - ... < 0 for y < 0 (right-hand rule).
    CHECK(sim::cross(w, r).z < 0.0);
    // The wing tip is some metres from the CG, the velocity differs by w x r.
    CHECK(sim::norm(at.position - s.position) > 4.0);
    CHECK(sim::norm(at.velocity - s.velocity) > 0.5);
    // A station that does not exist: zero.
    CHECK(sim::norm(f.jet.station_state(9).position) == 0.0);
}

// W06: station_state against no copy of its own formula. Proved: the velocity
// is the derivative of the position, the stations' y values, that z is carried,
// that the rotation term is there and large, and that the CG shift is applied
// in the direction fm's mass model gives. Not proved: the Earth-rate term
// (about 0.3 mm/s at this rate, far below the tolerances below).
VIPER_TEST("fm: station_state velocity is the derivative of its position (finite difference)") {
    using fm::Store;
    Flight f;
    // Asymmetric: a wing tank under the left wing (station 4), a missile on
    // the left underwing station (2) and one on the right tip (9).
    f.jet.set_loadout({Store::kNone, Store::kMerlin, Store::kNone, Store::kTank370, Store::kNone,
                       Store::kNone, Store::kNone, Store::kNone, Store::kMerlin});
    CHECK(f.place_ok());
    f.c.gear_down = false;
    f.c.throttle = f.jet.trim_throttle();
    f.c.roll = 1.0;
    f.c.pitch = 0.3;
    for (int i = 0; i < 400; ++i) {
        f.step();
    }
    CHECK(std::abs(f.jet.state().omega.x) > 1.0);  // rolling hard: the rotation term is large
    const double dt = fm::F16::kStep;
    const auto& data = f.jet.data();
    for (std::size_t k : {0u, 1u, 3u, 8u}) {
        const fm::F16::StationState a = f.jet.station_state(k);
        const sim::Vec3 v_jet = f.jet.state().velocity;  // before the step
        f.step();
        const fm::F16::StationState b = f.jet.station_state(k);
        const sim::Vec3 numeric = (b.position - a.position) * (1.0 / dt);
        const sim::Vec3 mean = (a.velocity + b.velocity) * 0.5;
        // Trapezoid error is O(w^2 r dt^2) and O(jerk dt^2): far below 5 cm/s.
        CHECK(sim::norm(numeric - mean) < 0.05);
        // The rotation term is there and large: rolling above 1 rad/s with
        // arms of metres, w x r is metres per second, not centimetres.
        CHECK(sim::norm(a.velocity - v_jet) > 1.0);
    }
    // The underwing station sits below the plane of the tips: z is carried
    // exactly (the CG shift moves x and y only). Pins the convention the W18
    // cz follow-up will change.
    const sim::Vec3 under = f.jet.station_state(1).position - f.jet.state().position;
    const sim::Vec3 under_body = sim::rotate(sim::conjugate(f.jet.state().attitude), under);
    CHECK(std::abs(under_body.z - data.stores.station[1].z) < 1e-8);
    // The CG shift is applied, in the direction the mass model gives: this
    // loadout is left-heavy (the tank inboard left outweighs the two pods),
    // so the right tip sits farther from the state point than its own y and
    // the left tip nearer. mass_properties is fm's mass model, not the arm
    // formula, so this does not copy the implementation.
    const fm::MassProperties m = fm::mass_properties(data.mass, data.aero->geometry(), f.jet.fuel(),
                                                     data.stores, f.jet.stores());
    CHECK(m.cg_right < -0.01);
    const sim::Vec3 d_right = sim::rotate(sim::conjugate(f.jet.state().attitude),
                                          f.jet.station_state(8).position - f.jet.state().position);
    const sim::Vec3 d_left = sim::rotate(sim::conjugate(f.jet.state().attitude),
                                         f.jet.station_state(0).position - f.jet.state().position);
    CHECK(d_right.y > data.stores.station[8].y + 0.01);
    CHECK(std::abs(d_left.y) < std::abs(data.stores.station[0].y) - 0.01);
    // Tip to tip: 2 y_tip whatever the attitude, the loadout or the CG. The
    // positions are ECEF coordinates of some 4.6e6 m, where one ulp is about
    // 1e-9 m, so 1e-8 leaves the last bits room to differ across platforms.
    const double span =
        sim::norm(f.jet.station_state(0).position - f.jet.station_state(8).position);
    CHECK(std::abs(span - 2.0 * data.stores.station[8].y) < 1e-8);
}

// W06: the store data names the weapon a store launches (text only: fm does
// not know the weapons module).
VIPER_TEST("fm: store data names its weapon, as text") {
    using fm::Store;
    const auto data = fm::F16Data::load(data_fm());
    CHECK(data->stores[Store::kKestrel].weapon == "kestrel");
    CHECK(data->stores[Store::kMerlin].weapon.empty());  // no such weapon in data/weapons yet
    CHECK(data->stores[Store::kTank370].weapon.empty());
    CHECK(data->stores[Store::kNone].weapon.empty());
    // The numbers are untouched by the text row (mass of the kestrel store).
    CHECK(data->stores[Store::kKestrel].mass == 90.0);

    // A text row is skipped by load_constants and read by load_text.
    const auto dir = std::filesystem::temp_directory_path() / "viper_w06_text_rows";
    std::filesystem::create_directories(dir);
    const auto file = dir / "s.csv";
    {
        std::ofstream out(file);
        out << "# header\nkey,value,unit,page,status,basis\nmass,12,kg,,tuning,x\n"
               "weapon,abc,text,,tuning,x\nother,,text,,tuning,x\n";
    }
    const auto k = fm::load_constants(file);
    CHECK(k.size() == 1 && k.at("mass") == 12.0);
    const auto t = fm::load_text(file);
    CHECK(t.size() == 2 && t.at("weapon") == "abc" && t.at("other").empty());
    std::filesystem::remove_all(dir);
}

// A heavier jet flies at a higher angle of attack, and an uneven load (one
// full tank) rolls the jet toward the tank: the roll-rate command system has
// no integrator, so the pilot holds the wings level with some stick.
VIPER_TEST("fm: stores in flight") {
    using fm::Store;
    Flight clean;
    CHECK(clean.place_ok());
    clean.sync();

    Flight f;
    f.jet.set_loadout({Store::kNone, Store::kNone, Store::kNone, Store::kTank370, Store::kNone,
                       Store::kTank370, Store::kNone, Store::kNone, Store::kNone});
    CHECK(f.place_ok());
    f.sync();
    CHECK(f.fd.alpha_deg > clean.fd.alpha_deg + 0.5);
    CHECK(f.fd.mass > clean.fd.mass + 2400.0);

    Flight u;
    u.jet.set_loadout({Store::kNone, Store::kNone, Store::kNone, Store::kNone, Store::kNone,
                       Store::kTank370, Store::kNone, Store::kNone, Store::kNone});
    CHECK(u.place_ok());
    u.c.gear_down = false;
    u.c.throttle = u.jet.trim_throttle();
    u.sync();
    for (int i = 0; i < 400 * 3; ++i) {
        u.step();
    }
    const double free_bank = u.fd.roll * kDeg;
    CHECK(free_bank > 2.0);  // hands off: right wing (the tank) goes down
    for (int i = 0; i < 400 * 15; ++i) {
        u.c.roll = roll_to(u.fd, 0.0);
        u.step();
    }
    std::printf(
        "  one full tank on station 6: bank %.1f deg after 3 s hands off; held at %.1f deg "
        "with %.2f stick, aileron %.2f deg\n",
        free_bank, u.fd.roll * kDeg, u.c.roll, u.jet.surfaces().da);
    // The helper is a plain proportional pilot, so a small steady bank remains.
    CHECK(std::abs(u.fd.roll * kDeg) < 8.0);
    CHECK(std::abs(u.fd.rates_dps.x) < 0.5);
    CHECK(u.c.roll < -0.05);
    CHECK(!u.jet.failed());

    // Dropping it gives the clean mass back.
    u.jet.release(5);
    u.sync();
    CHECK(near(u.fd.mass, clean.fd.mass, 60.0));
}

// Store drag is an estimate by a textbook method (DR-53): the test checks
// the sums and that the jet needs more thrust, not the size of the drag.
VIPER_TEST("fm: loadout text") {
    using fm::Store;
    const auto l = fm::parse_loadout("merlin,kestrel,-,tank370,none,tank370,-,kestrel,merlin");
    CHECK(l.has_value());
    if (l) {
        CHECK((*l)[0] == Store::kMerlin && (*l)[1] == Store::kKestrel && (*l)[2] == Store::kNone);
        CHECK((*l)[3] == Store::kTank370 && (*l)[4] == Store::kNone && (*l)[8] == Store::kMerlin);
    }
    CHECK(!fm::parse_loadout("kestrel,kestrel").has_value());          // not nine
    CHECK(!fm::parse_loadout("-,-,-,-,-,-,-,-,-,-").has_value());      // ten
    CHECK(!fm::parse_loadout("tank370,-,-,-,-,-,-,-,-").has_value());  // tank on the tip
    CHECK(!fm::parse_loadout("-,-,-,kestrel,-,-,-,-,-").has_value());  // missile inboard
    CHECK(!fm::parse_loadout("-,-,-,-,bomb,-,-,-,-").has_value());     // unknown
}

VIPER_TEST("fm: stores add drag") {
    using fm::Store;
    const auto data = fm::F16Data::load(data_fm());
    fm::StoresState two;
    two.store[3] = Store::kTank370;
    two.store[5] = Store::kTank370;
    fm::StoresState one;
    one.store[5] = Store::kTank370;
    const fm::StoreDrag none = fm::store_drag(data->stores, fm::StoresState{}, 0.9);
    const fm::StoreDrag sym = fm::store_drag(data->stores, two, 0.9);
    const fm::StoreDrag uneven = fm::store_drag(data->stores, one, 0.9);
    CHECK(none.area == 0.0);
    CHECK(sym.area > 0.0 && std::abs(sym.area_right) < 1e-12);
    CHECK(near(uneven.area, 0.5 * sym.area, 1e-12));
    CHECK(near(uneven.area_right, uneven.area * data->stores.station[5].y, 1e-12));
    // Above Mach 1 the tanks cost more (wave drag).
    CHECK(fm::store_drag(data->stores, two, 1.2).area > 2.0 * sym.area);

    // Empty tanks: nearly the clean weight, more throttle for the same speed.
    Flight clean;
    CHECK(clean.place_ok());
    Flight f;
    f.jet.set_loadout({Store::kNone, Store::kNone, Store::kNone, Store::kTank370, Store::kNone,
                       Store::kTank370, Store::kNone, Store::kNone, Store::kNone},
                      0.0);
    CHECK(f.place_ok());
    CHECK(f.jet.trim_throttle() > clean.jet.trim_throttle());
    const double wing = data->aero->geometry().wing_area;
    std::printf(
        "  two tanks: drag area %.3f m2 (CD %.4f) at Mach 0.9, %.3f m2 (CD %.4f) at "
        "Mach 1.2; trim throttle %.3f against %.3f clean\n",
        sym.area, sym.area / wing, fm::store_drag(data->stores, two, 1.2).area,
        fm::store_drag(data->stores, two, 1.2).area / wing, f.jet.trim_throttle(),
        clean.jet.trim_throttle());

    // One empty tank on the right wing pulls the nose to the right.
    Flight u;
    u.jet.set_loadout({Store::kNone, Store::kNone, Store::kNone, Store::kNone, Store::kNone,
                       Store::kTank370, Store::kNone, Store::kNone, Store::kNone},
                      0.0);
    CHECK(u.place_ok());
    u.c.gear_down = false;
    u.c.throttle = u.jet.trim_throttle();
    u.sync();
    const double heading0 = u.fd.heading;
    for (int i = 0; i < 400 * 2; ++i) {
        u.c.roll = roll_to(u.fd, 0.0);
        u.step();
    }
    CHECK(u.fd.heading > heading0);
    CHECK(!u.jet.failed());
}

VIPER_TEST("fm: fuel burn moves the CG") {
    Flight f;
    CHECK(f.jet.place_in_air(kNellisLat, kNellisLon, 3000.0, 0.0, 200.0, f.atm, 1.0));
    f.sync();
    const auto d0 = f.fd;
    f.c.gear_down = false;
    f.c.throttle = 1.0;
    for (int i = 0; i < 400 * 60; ++i) {
        f.c.pitch = pitch_for_altitude(f.fd, 3000.0);
        f.step();
    }
    std::printf("  60 s full AB: fuel %.0f -> %.0f kg, xcg %.4f -> %.4f\n", d0.fuel, f.fd.fuel,
                d0.xcg, f.fd.xcg);
    CHECK(f.fd.fuel < d0.fuel - 300.0);
    CHECK(f.fd.xcg > d0.xcg);
}

VIPER_TEST("fm: deterministic") {
    auto run = [] {
        Flight f;
        f.jet.place_in_air(kNellisLat, kNellisLon, 3000.0, 0.3, 180.0, f.atm, 0.7);
        f.c.gear_down = false;
        f.c.throttle = 0.9;
        for (int i = 0; i < 400 * 5; ++i) {
            f.c.roll = i < 800 ? 0.6 : -0.4;
            f.c.pitch = 0.3;
            f.step();
        }
        return f.jet.state();
    };
    const auto a = run();
    const auto b = run();
    CHECK(a.position == b.position && a.velocity == b.velocity && a.attitude == b.attitude &&
          a.omega == b.omega);
}

// --- structure (roadmap step 2) -------------------------------------------------

// Data read once and shared: aircraft built from one F16Data fly exactly
// like an aircraft that read the files itself.
VIPER_TEST("fm: shared data flies like private data") {
    const auto data = fm::F16Data::load(data_fm());
    CHECK(data->fingerprint != 0);
    CHECK(fm::F16Data::load(data_fm())->fingerprint == data->fingerprint);
    fm::F16 own{data_fm()};
    fm::F16 a{data}, b{data};
    CHECK(&a.data() == &b.data());
    CHECK(own.data().fingerprint == data->fingerprint);
    const fm::Atmosphere atm{};
    const fm::FlatTerrain ground{kNellisElevation};
    for (fm::F16* jet : {&own, &a, &b}) {
        CHECK(jet->place_in_air(kNellisLat, kNellisLon, 3000.0, 0.3, 180.0, atm, 0.7));
    }
    fm::Controls c;
    c.gear_down = false;
    c.throttle = 0.9;
    for (int i = 0; i < 400 * 3; ++i) {
        c.roll = i < 500 ? 0.6 : -0.4;
        c.pitch = 0.3;
        for (fm::F16* jet : {&own, &a, &b}) {
            jet->step(c, ground, atm);
        }
    }
    std::array<double, fm::F16::kMaxStateSize> s0{}, s1{}, s2{};
    const std::size_t n = own.save_state(s0);
    CHECK(n > 0 && a.save_state(s1) == n && b.save_state(s2) == n);
    CHECK(s0 == s1 && s1 == s2);
}

VIPER_TEST("fm: state values have names and a layout hash") {
    const auto data = fm::F16Data::load(data_fm());
    const fm::F16 a{data}, b{data};
    const auto names = a.state_names();
    CHECK(names.size() == a.state_size());
    CHECK(names.size() <= fm::F16::kMaxStateSize);
    CHECK(names.front() == "body.position.x");
    auto sorted = names;
    std::sort(sorted.begin(), sorted.end());
    CHECK(std::adjacent_find(sorted.begin(), sorted.end()) == sorted.end());  // all different
    CHECK(std::find(names.begin(), names.end(), "flcs.integrator") != names.end());
    CHECK(std::find(names.begin(), names.end(), "engine.power") != names.end());
    CHECK(a.state_layout() == b.state_layout() && a.state_layout() != 0);
}

VIPER_TEST("fm: mass part") {
    const auto data = fm::F16Data::load(data_fm());
    const fm::F16Geometry& g = data->aero->geometry();
    const auto full = fm::mass_properties(data->mass, g, data->mass.fuel_max);
    const auto empty = fm::mass_properties(data->mass, g, 0.0);
    CHECK(near(full.m, 12211.0, 1.0));  // 8,936 + 100 + 3,175 kg
    CHECK(near(empty.m, 9036.0, 1.0));
    CHECK(near(full.xcg, data->mass.cg_full, 1e-12));
    CHECK(near(empty.xcg, data->mass.cg_empty, 1e-12));
    CHECK(near(full.ixx / empty.ixx, full.m / empty.m, 1e-12));
    CHECK(near(full.cg_aft, (full.xcg - g.xcg_ref) * g.mac, 1e-12));
}

// The gear part alone: no force in the air, and on the ground the three
// wheels carry the weight of the settled jet.
VIPER_TEST("fm: gear part carries the weight") {
    Flight f;
    f.jet.place_on_ground(kNellisLat, kNellisLon, kRunwayHeading, f.ground, 0.0, 1.0);
    f.sync();
    const fm::F16Data& data = f.jet.data();
    const auto m = fm::mass_properties(data.mass, data.aero->geometry(), f.jet.fuel());
    fm::GearInput in;
    in.position = f.jet.state().position;
    in.velocity = f.jet.state().velocity;
    in.attitude = f.jet.state().attitude;
    in.cg_aft = m.cg_aft;
    in.brake_left = in.brake_right = 1.0;
    const fm::GearForces on = fm::gear_forces(data.gear, in, f.ground);
    double lift = 0.0;
    for (const fm::WheelForce& w : on) {
        CHECK(w.contact);
        lift -= w.force.z;  // body z is down
    }
    std::printf("  settled: wheels carry %.0f N of %.0f N\n", lift, m.m * 9.80665);
    CHECK(near(lift, m.m * 9.80665, 0.02 * m.m * 9.80665));
    // The two main wheels carry the same load, and most of it.
    CHECK(near(on[1].force.z, on[2].force.z, 0.01 * std::abs(on[1].force.z)));
    CHECK(std::abs(on[1].force.z) > 2.0 * std::abs(on[0].force.z));

    const fm::FlatTerrain far_below{kNellisElevation - 100.0};
    for (const fm::WheelForce& w : fm::gear_forces(data.gear, in, far_below)) {
        CHECK(!w.contact);
        CHECK(w.force.x == 0.0 && w.force.y == 0.0 && w.force.z == 0.0);
    }
}

// A value that is not a finite number stops the aircraft at its last good
// state instead of spreading.
VIPER_TEST("fm: non-finite state stops the aircraft") {
    Flight f;
    CHECK(f.place_ok());
    std::array<double, fm::F16::kMaxStateSize> buf{};
    const std::size_t n = f.jet.save_state(buf);
    const auto names = f.jet.state_names();
    const auto it = std::find(names.begin(), names.end(), "body.omega.y");
    CHECK(it != names.end());
    buf[static_cast<std::size_t>(it - names.begin())] = std::numeric_limits<double>::quiet_NaN();
    CHECK(f.jet.load_state(std::span<const double>{buf.data(), n}));
    CHECK(!f.jet.failed());
    const double t0 = f.jet.time();
    const auto p0 = f.jet.state().position;
    f.jet.step(f.c, f.ground, f.atm);
    CHECK(f.jet.failed());
    f.jet.step(f.c, f.ground, f.atm);
    CHECK(f.jet.time() == t0);
    CHECK(f.jet.state().position == p0);
    // A new start clears it.
    CHECK(f.place_ok());
    CHECK(!f.jet.failed());
}
