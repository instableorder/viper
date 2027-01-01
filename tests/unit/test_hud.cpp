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
#include <string>
#include <vector>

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
    in.has_target = v.has_target;
    in.target_ecef = v.target_ecef;
    in.shoot_cue = v.shoot_cue;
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

bool same_segment(const hud::Segment& a, const hud::Segment& b) {
    return a.a.az == b.a.az && a.a.el == b.a.el && a.b.az == b.b.az && a.b.el == b.b.el;
}

// The segments `on` has that `off` lacks.
std::vector<hud::Segment> added_segments(const hud::Frame& off, const hud::Frame& on) {
    std::vector<hud::Segment> out;
    for (const hud::Segment& s : on.lines) {
        const bool shared = std::any_of(off.lines.begin(), off.lines.end(),
                                        [&](const hud::Segment& o) { return same_segment(o, s); });
        if (!shared) {
            out.push_back(s);
        }
    }
    return out;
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

// What the pilot sees of the F-16C cockpit model's combiner at its sides: a
// fixed symbol outside it is never seen.
VIPER_TEST("hud: the scales, numbers and cues fit the combiner glass") {
    hud::Input in = input_from(level_flight());
    in.altitude = 15000.0;  // five digits
    in.gear_down = false;
    in.seeker_locked = true;
    in.shoot_cue = true;
    in.steering = mission::Steering{.distance_nm = 999.0, .time_s = 1e6};
    constexpr double kLadderReach = 3.3;
    int outside = 0;
    for (const hud::Segment& s : hud::build(in).lines) {
        for (const hud::Point& p : {s.a, s.b}) {
            if (std::abs(p.az) > kLadderReach &&
                (std::abs(p.az) > 6.3 || p.el < -11.0 || p.el > 2.5)) {
                ++outside;
            }
        }
    }
    CHECK(outside == 2);  // the horizon line's two ends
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

// Review 189 m3: the bearing/range math the HUD's target box and the FCR's
// blip share lives in one pure helper. A target to the right gives bearing
// +90, to the left -90 — a mirrored sign cannot slip through — the range is
// the slant range in NM, and the attitude turns the body frame with the
// jet.
VIPER_TEST("hud: the target bearing is right positive") {
    const sim::Quat identity{};
    const hud::TargetBearingRange right =
        hud::target_bearing_range({0.0, 0.0, 0.0}, identity, {0.0, 1852.0, 0.0});
    CHECK(std::abs(hud::angles(right.body).az - 90.0) < 1e-9);
    CHECK(std::abs(right.range_nm - 1.0) < 1e-9);
    const hud::TargetBearingRange left =
        hud::target_bearing_range({0.0, 0.0, 0.0}, identity, {0.0, -1852.0, 0.0});
    CHECK(std::abs(hud::angles(left.body).az + 90.0) < 1e-9);
    // The jet yawed 90 deg right (facing ECEF +y): the target that was on
    // its right is now dead ahead — the attitude is applied, not ignored.
    constexpr double kPi = 3.14159265358979323846;
    const sim::Quat yaw90{std::cos(0.25 * kPi), 0.0, 0.0, std::sin(0.25 * kPi)};
    const hud::TargetBearingRange ahead =
        hud::target_bearing_range({0.0, 0.0, 0.0}, yaw90, {0.0, 1852.0, 0.0});
    CHECK(std::abs(hud::angles(ahead.body).az) < 1e-9);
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
    // annunciator corner (right of az 3.6, above el 0.4), clear of the flight
    // symbols; the readouts are the same either way.
    for (const hud::Segment& s : on.lines) {
        const bool shared =
            std::any_of(off.lines.begin(), off.lines.end(), [&](const hud::Segment& o) {
                return o.a.az == s.a.az && o.a.el == s.a.el && o.b.az == s.b.az && o.b.el == s.b.el;
            });
        if (!shared) {
            CHECK(s.a.az > 3.6 && s.b.az > 3.6);
            CHECK(s.a.el > 0.4 && s.b.el > 0.4);
        }
    }
    CHECK(on.readouts.airspeed_kt == off.readouts.airspeed_kt);
    CHECK(on.readouts.altitude_ft == off.readouts.altitude_ft);
    CHECK(on.readouts.heading_deg == off.readouts.heading_deg);
}

// Row 21 (crude-fight slice): the target picture — the box, the reticle
// basket and the slant range at the target's HUD angle, and nothing
// target-related without a target. build() stays pure: the same Input gives
// the same lines.
VIPER_TEST("hud: the target picture appears only with a target, at the target's angle") {
    const flight::JetView v = level_flight();
    hud::Input in = input_from(v);
    CHECK(!in.has_target);
    const hud::Frame dark = hud::build(in);
    CHECK(dark.readouts.target_range_nm == 0.0);
    // A target 10 deg right, 2 deg up, 20 NM out: its ECEF position from the
    // jet's attitude and the HUD's own direction convention.
    const sim::Vec3 dir = sim::rotate(v.attitude, hud::direction({10.0, 2.0}));
    in.has_target = true;
    in.target_ecef = v.ecef + dir * (20.0 * 1852.0);
    const hud::Frame lit = hud::build(in);
    CHECK(lit.readouts.target_range_nm == 20.0);
    // Pure: the same input again, the same lines.
    const hud::Frame again = hud::build(in);
    CHECK(again.lines.size() == lit.lines.size());
    for (std::size_t i = 0; i < lit.lines.size(); ++i) {
        CHECK(same_segment(again.lines[i], lit.lines[i]));
    }
    // Everything the target adds sits at the target's angle (az 10, el
    // 2): the box spans +-1 deg, the range text hangs below it, the basket
    // is on the target. A box drawn off the angle fails the per-segment
    // window and the centroid of the added segments' azimuths (review 189:
    // a 2-deg-off box must not pass). The readouts are the same either way.
    const std::vector<hud::Segment> added = added_segments(dark, lit);
    CHECK(!added.empty());
    double az_sum = 0.0;
    for (const hud::Segment& s : added) {
        CHECK(std::abs(s.a.az - 10.0) < 1.5 && std::abs(s.b.az - 10.0) < 1.5);
        CHECK(s.a.el > -2.0 && s.a.el < 6.0 && s.b.el > -2.0 && s.b.el < 6.0);
        az_sum += s.a.az + s.b.az;
    }
    CHECK(std::abs(az_sum / (2.0 * static_cast<double>(added.size())) - 10.0) < 0.75);
    CHECK(lit.readouts.airspeed_kt == dark.readouts.airspeed_kt);
    CHECK(lit.readouts.altitude_ft == dark.readouts.altitude_ft);
    CHECK(lit.readouts.heading_deg == dark.readouts.heading_deg);
}

// The HUD is a front field: a target behind the pilot paints nothing, and
// the range readout stays 0.
VIPER_TEST("hud: a target behind the pilot paints nothing") {
    const flight::JetView v = level_flight();
    hud::Input in = input_from(v);
    const hud::Frame dark = hud::build(in);
    const sim::Vec3 dir = sim::rotate(v.attitude, hud::direction({170.0, 0.0}));
    in.has_target = true;
    in.target_ecef = v.ecef + dir * (20.0 * 1852.0);
    const hud::Frame lit = hud::build(in);
    CHECK(lit.lines.size() == dark.lines.size());
    CHECK(lit.readouts.target_range_nm == 0.0);
}

// Row 21: the shoot cue — a boxed cue upper right, above the LOCK cue's
// box, while the shot is valid (JetView::shoot_cue). An annunciator like
// the LOCK cue: it shows with an IR lock and no radar target too.
VIPER_TEST("hud: the shoot cue appears only when the shot is valid") {
    const flight::JetView v = level_flight();
    hud::Input in = input_from(v);
    const hud::Frame off = hud::build(in);
    in.shoot_cue = true;
    const hud::Frame on = hud::build(in);
    CHECK(on.lines.size() > off.lines.size());
    for (const hud::Segment& s : added_segments(off, on)) {
        // Upper-right annunciator corner, above the LOCK cue's box (el 0.5
        // to 1.3); clear of the flight symbols.
        CHECK(s.a.az > 3.6 && s.b.az > 3.6);
        CHECK(s.a.el > 1.4 && s.b.el > 1.4);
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

VIPER_TEST("sun: a date and time as text, to the minute or the second") {
    const double noon = sim::days_since_j2000(2026, 6, 21, 12.0);
    CHECK(sim::parse_utc_days("2026-06-21T12:00") == noon);
    CHECK(sim::parse_utc_days("2026-06-21 12:00:00") == noon);
    const auto later = sim::parse_utc_days("2026-06-21T12:00:36");
    CHECK(later && std::abs(*later - noon - 0.01 / 24.0) < 1e-9);
    for (const char* wrong : {"2026-06-21T12:00:60", "2026-06-21T12:00:", "2026-06-21T12:00Z",
                              "2026-06-21T12:00-07", "2026-06-21T12:00:-1", ""}) {
        CHECK(!sim::parse_utc_days(wrong).has_value());
    }
    CHECK(sim::utc_text(noon) == "2026-06-21T12:00:00Z");
    for (const char* text : {"2024-02-29T23:59:59", "2000-01-01T00:00:00", "1999-12-31T06:07:08"}) {
        CHECK(sim::utc_text(sim::parse_utc_days(text).value_or(0.0)) == std::string{text} + "Z");
    }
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
