// M5 HUD and sun tests: the HUD shows what the flight model computes, its
// symbols sit where the attitude says, and the sun is where the almanac says.
#include "test_harness.hpp"

#include <viper/flight/flight.hpp>
#include <viper/hud/hud.hpp>
#include <viper/session/session.hpp>
#include <viper/sim/geo.hpp>
#include <viper/sim/sun.hpp>
#include <viper/sim/units.hpp>
#include <viper/sim/world.hpp>

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <memory>

using namespace viper;

namespace {

constexpr double kDeg = 57.29577951308232;

hud::Input input_from(const flight::JetView& v) {
    hud::Input in;
    in.ecef = v.ecef;
    in.attitude = v.attitude;
    in.velocity = v.velocity;
    in.cas = v.data.cas;
    in.mach = v.data.mach;
    in.altitude = v.data.altitude;
    in.nz = v.data.nz;
    in.alpha_deg = v.data.alpha_deg;
    in.heading = v.data.heading;
    in.gear_down = v.gear > 0.5;
    in.seeker_locked = v.seeker_locked;
    return in;
}

// Trimmed level flight at 10,000 ft, 350 kt true, heading 120.
flight::JetView level_flight() {
    sim::World world{1};
    session::Session f_session{world, std::filesystem::path(VIPER_DATA_DIR), nullptr};
    flight::Flight& f = f_session.flight;
    flight::Spawn s;
    s.lat_deg = 36.5;
    s.lon_deg = -115.5;
    s.heading_deg = 120.0;
    s.altitude = 3048.0;
    s.tas = 350.0 * 1852.0 / 3600.0;
    f.populate(world, s);
    for (int i = 0; i < 400; ++i) {  // one second
        world.step();
    }
    return f.view(world);
}

}  // namespace

VIPER_TEST("hud: readouts match the flight model") {
    const flight::JetView v = level_flight();
    const hud::Frame f = hud::build(input_from(v));
    CHECK(f.readouts.airspeed_kt == static_cast<int>(std::lround(v.data.cas / (1852.0 / 3600.0))));
    CHECK(std::abs(f.readouts.altitude_ft - v.data.altitude / 0.3048) <= 5.0);
    CHECK(f.readouts.altitude_ft % 10 == 0);
    const double hdg = std::fmod(v.data.heading * kDeg + 360.0, 360.0);
    CHECK(std::abs(f.readouts.heading_deg - hdg) <= 0.5 ||
          std::abs(f.readouts.heading_deg - hdg) >= 359.5);
    CHECK(std::abs(f.readouts.mach - v.data.mach) <= 0.005 + 1e-9);
    CHECK(std::abs(f.readouts.g - v.data.nz) <= 0.05 + 1e-9);
    CHECK(std::abs(f.readouts.alpha - v.data.alpha_deg) <= 0.05 + 1e-9);
    CHECK(!f.lines.empty());
}

VIPER_TEST("hud: horizon and flight path marker in level flight") {
    const flight::JetView v = level_flight();
    const hud::Frame f = hud::build(input_from(v));
    // The horizon line sits at minus the pitch angle; in level flight the
    // flight path marker sits on it, alpha below the boresight.
    CHECK(std::abs(f.horizon.el + v.data.pitch * kDeg) < 0.2);
    CHECK(std::abs(f.fpm.el - f.horizon.el) < 0.5);
    CHECK(std::abs(f.fpm.el + v.data.alpha_deg) < 0.5);
    CHECK(std::abs(f.fpm.az) < 0.5);
}

VIPER_TEST("hud: directions and angles round-trip") {
    for (const hud::Point p :
         {hud::Point{0.0, 0.0}, hud::Point{-12.5, 3.0}, hud::Point{8.0, -14.0}}) {
        const hud::Point q = hud::angles(hud::direction(p));
        CHECK(std::abs(q.az - p.az) < 1e-9 && std::abs(q.el - p.el) < 1e-9);
    }
    const sim::Vec3 fwd = hud::direction({0.0, 0.0});
    CHECK(std::abs(fwd.x - 1.0) < 1e-12);
    const sim::Vec3 up = hud::direction({0.0, 10.0});
    CHECK(up.z < 0.0);  // body z is down
}

// W10b P4b: the seeker lock cue — a boxed LOCK, upper right, only while the
// rail seeker holds a lock (the same JetView field the lock tone reads).
VIPER_TEST("hud: the seeker lock cue appears only when the seeker is locked") {
    const flight::JetView v = level_flight();
    hud::Input in = input_from(v);
    const hud::Frame off = hud::build(in);
    in.seeker_locked = true;
    const hud::Frame on = hud::build(in);
    CHECK(on.lines.size() > off.lines.size());
    // The cue is new segments and nothing else changes: every segment the
    // locked frame has that the unlocked one lacks sits in the upper-right
    // annunciator corner (right of az 10, above el 1), clear of the flight
    // symbols; the readouts are the same either way.
    for (const hud::Segment& s : on.lines) {
        const bool shared = std::any_of(
            off.lines.begin(), off.lines.end(), [&](const hud::Segment& o) {
                return o.a.az == s.a.az && o.a.el == s.a.el && o.b.az == s.b.az && o.b.el == s.b.el;
            });
        if (!shared) {
            CHECK(s.a.az > 10.0 && s.b.az > 10.0);
            CHECK(s.a.el > 1.0 && s.b.el > 1.0);
        }
    }
    CHECK(on.readouts.airspeed_kt == off.readouts.airspeed_kt);
    CHECK(on.readouts.altitude_ft == off.readouts.altitude_ft);
    CHECK(on.readouts.heading_deg == off.readouts.heading_deg);
}

VIPER_TEST("sun: elevation at Nellis on the June solstice and the equinox") {
    const auto elevation = [](double days, double lat, double lon) {
        const sim::Vec3 s = sim::sun_direction_ecef(days);
        const auto ned = sim::geo::ned_frame(sim::degrees(lat), sim::degrees(lon));
        return std::asin(-sim::dot(s, ned.down)) * kDeg;
    };
    // Highest elevation over the day = 90 - latitude + declination.
    double best = -90.0;
    for (int m = 0; m < 24 * 60; ++m) {
        best =
            std::max(best, elevation(sim::days_since_j2000(2026, 6, 21, m / 60.0), 36.24, -115.03));
    }
    CHECK(std::abs(best - (90.0 - 36.24 + 23.44)) < 0.2);
    // March equinox 2026 (20 March, 14:46 UTC): declination about zero.
    best = -90.0;
    for (int m = 0; m < 24 * 60; ++m) {
        best =
            std::max(best, elevation(sim::days_since_j2000(2026, 3, 20, m / 60.0), 36.24, -115.03));
    }
    CHECK(std::abs(best - (90.0 - 36.24)) < 0.3);
    // Local solar noon at 115.03 W is near 19:40 UTC: the sun is south then.
    const double days = sim::days_since_j2000(2026, 6, 21, 19.0 + 40.0 / 60.0);
    const auto ned = sim::geo::ned_frame(sim::degrees(36.24), sim::degrees(-115.03));
    const sim::Vec3 s = sim::sun_direction_ecef(days);
    CHECK(sim::dot(s, ned.north) < 0.0);
    CHECK(std::abs(sim::dot(s, ned.east)) < 0.05);
}

VIPER_TEST("hud: a crosswind moves the flight path marker sideways, not the airspeed") {
    const auto fly = [](double wind_kt) {
        sim::World world{1};
        session::Session f_session{world, std::filesystem::path(VIPER_DATA_DIR), nullptr};
        flight::Flight& f = f_session.flight;
        flight::Spawn s;
        s.lat_deg = 36.5;
        s.lon_deg = -115.5;
        s.heading_deg = 0.0;
        s.altitude = 3048.0;
        s.tas = 240.0 * 1852.0 / 3600.0;
        s.wind_from_deg = 270.0;  // from the left
        s.wind_kt = wind_kt;
        f.populate(world, s);
        for (int i = 0; i < 400; ++i) {
            world.step();
        }
        return f.view(world);
    };
    const flight::JetView calm = fly(0.0);
    const flight::JetView windy = fly(10.0);
    // The jet flies in the air mass: same airspeed, alpha and sideslip.
    CHECK(std::abs(windy.data.tas - calm.data.tas) < 0.05);
    CHECK(std::abs(windy.data.alpha_deg - calm.data.alpha_deg) < 0.02);
    CHECK(std::abs(windy.data.beta_deg) < 0.05);
    // Over the ground it drifts right: atan(10 / 240) = 2.4 degrees.
    const hud::Frame fc = hud::build(input_from(calm));
    const hud::Frame fw = hud::build(input_from(windy));
    CHECK(std::abs(fc.fpm.az) < 0.05);
    CHECK(std::abs(fw.fpm.az - 2.39) < 0.1);
    CHECK(std::abs(fw.fpm.el - fc.fpm.el) < 0.05);
}
