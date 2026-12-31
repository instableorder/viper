// The way to a steerpoint, and the bank that leads there.
#include "../fm/pilot.hpp"
#include "test_harness.hpp"

#include <viper/fm/f16.hpp>
#include <viper/fm/f16_data.hpp>
#include <viper/mission/route.hpp>
#include <viper/mission/steering.hpp>
#include <viper/sim/geo.hpp>
#include <viper/sim/units.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <filesystem>
#include <fstream>
#include <string>

namespace mission = viper::mission;
namespace sim = viper::sim;
using mission::Steering;
using mission::Steerpoint;

namespace {

constexpr double kRadians = 0.017453292519943295;
constexpr double kKnot = 1852.0 / 3600.0;
constexpr double kLat = 36.5;
constexpr double kLon = -115.5;
constexpr double kSea = -28.0;  // m above the ellipsoid

bool near(double a, double b, double tolerance) {
    return std::abs(a - b) <= tolerance;
}

struct Flying {
    double heading_deg = 0.0;
    double bank_deg = 0.0;
    double knots = 420.0;
    double drift_deg = 0.0;  // of the track, right of the nose
};

mission::Motion motion(const Flying& f) {
    const sim::Angle lat = sim::degrees(kLat);
    const sim::Angle lon = sim::degrees(kLon);
    const sim::geo::NedFrame ned = sim::geo::ned_frame(lat, lon);
    const double track = (f.heading_deg + f.drift_deg) * kRadians;
    mission::Motion m;
    m.altitude = 6000.0;
    m.ecef = sim::geo::to_ecef({lat, lon, sim::metres(m.altitude + kSea)});
    m.velocity = (ned.north * std::cos(track) + ned.east * std::sin(track)) * (f.knots * kKnot);
    m.attitude = viper::fm::attitude_from_euler(
        kLat * kRadians, kLon * kRadians, f.heading_deg * kRadians, 0.03, f.bank_deg * kRadians);
    return m;
}

Steerpoint away(double north_deg, double east_deg) {
    Steerpoint s;
    s.lat_deg = kLat + north_deg;
    s.lon_deg = kLon + east_deg;
    s.altitude_ft = 12'000.0;
    return s;
}

}  // namespace

VIPER_TEST("steering: course, distance, time and place of a steerpoint") {
    const Steering s = mission::steer_to(away(1.0, 0.0), motion({}));
    CHECK(near(s.course_deg, 0.0, 1e-6));
    CHECK(near(s.distance_nm, 59.92, 0.02));
    CHECK(near(s.time_s, s.distance_nm / 420.0 * 3600.0, 1e-6));
    CHECK(near(s.off_nose_deg, 0.0, 1e-6));
    CHECK(near(s.roll_deg, 0.0, 1e-6));  // on course and level
    const sim::geo::Geodetic at = sim::geo::to_geodetic(s.ecef);
    CHECK(
        near(at.height.si(), 12'000.0 * 0.3048 + kSea, 1e-3));  // above the sea, not the ellipsoid
    CHECK(near(sim::to_degrees(at.latitude), kLat + 1.0, 1e-9));
}

VIPER_TEST("steering: the bank leads the shorter way round, and no steeper than it may") {
    const Steerpoint north = away(1.0, 0.0);
    const auto roll = [&north](const Flying& f) {
        return mission::steer_to(north, motion(f)).roll_deg;
    };
    CHECK(near(roll({.heading_deg = 350.0}), 20.0, 1e-6));  // 10 degrees off, across north
    CHECK(near(roll({.heading_deg = 10.0}), -20.0, 1e-6));
    CHECK(near(roll({.heading_deg = 270.0}), mission::kSteepestBank, 1e-6));
    CHECK(near(roll({.heading_deg = 179.0}), -mission::kSteepestBank, 1e-6));
    CHECK(near(roll({.heading_deg = 181.0}), mission::kSteepestBank, 1e-6));
    // Nothing more to roll at the bank it asks for.
    CHECK(near(roll({.heading_deg = 350.0, .bank_deg = 20.0}), 0.0, 1e-6));
    // On its back to the left it rolls right, through upright, though left is shorter.
    CHECK(near(roll({.heading_deg = 270.0, .bank_deg = -140.0}), 195.0, 1e-6));
}

VIPER_TEST("steering: the wind counts for the bank, the nose for where it is") {
    const Steering s =
        mission::steer_to(away(1.0, 0.0), motion({.heading_deg = 355.0, .drift_deg = 5.0}));
    CHECK(near(s.roll_deg, 0.0, 1e-6));
    CHECK(near(s.off_nose_deg, 5.0, 1e-6));
}

VIPER_TEST("steering: behind, over the steerpoint, and at a stand there are numbers too") {
    CHECK(near(std::abs(mission::steer_to(away(-1.0, 0.0), motion({})).off_nose_deg), 180.0, 1e-6));
    const Steering over = mission::steer_to(away(0.0, 0.0), motion({}));
    CHECK(near(over.distance_nm, 0.0, 1e-6));
    CHECK(std::isfinite(over.roll_deg) && std::isfinite(over.off_nose_deg));
    const Steering parked = mission::steer_to(away(1.0, 0.0), motion({.knots = 0.0}));
    CHECK(near(parked.roll_deg, 0.0, 1e-6));  // by the nose, without a track
    CHECK(parked.time_s > 24.0 * 3600.0);
    CHECK(std::isfinite(parked.time_s));
}

// A pilot who holds height and speed, and otherwise only rolls towards the cue.
VIPER_TEST("steering: whoever follows it flies the example route") {
    namespace fm = viper::fm;
    namespace fmtest = viper::fmtest;
    constexpr double kCueReach = 15.0;    // degrees to roll that the HUD can tell apart
    constexpr double kAltitude = 6000.0;  // m
    constexpr double kSpeed = 420.0 * kKnot;
    // The stick does nothing until it is pushed this hard.
    constexpr double kBreakout = fm::F16Flcs::kRollBreakout / fm::F16Flcs::kRollForce;
    std::string error;
    const mission::Route route =
        mission::load_route(std::filesystem::path{VIPER_DATA_DIR} / "routes" / "ranges.route",
                            error)
            .value_or(mission::Route{});
    CHECK(route.size() == 14);
    fm::F16 jet{fm::F16Data::load(fmtest::data_fm())};
    const fm::Atmosphere air;
    const fm::FlatTerrain ground{fmtest::kNellisElevation};
    CHECK(jet.place_in_air(route[1].lat_deg * kRadians, route[1].lon_deg * kRadians, kAltitude, 0.0,
                           kSpeed, air, 0.7));
    fm::Controls controls;
    controls.gear_down = false;
    double farthest = 0.0;     // nautical miles, of the closest to each steerpoint
    double latest_turn = 0.0;  // the bank with two miles to go: long since on course
    for (std::size_t i = 2; i < route.size(); ++i) {
        double closest = 1e9;
        double bank_near = 0.0;
        for (int tick = 0; tick < 15 * 60 * 400; ++tick) {
            const fm::FlightData now = jet.flight_data(air);
            const Steering s = mission::steer_to(route[i], {.ecef = jet.state().position,
                                                            .velocity = jet.state().velocity,
                                                            .attitude = jet.state().attitude,
                                                            .altitude = now.altitude});
            if (s.distance_nm > 2.0) {
                bank_near = now.roll / kRadians;
            }
            if (s.distance_nm > closest && closest < 3.0) {
                break;
            }
            closest = std::min(closest, s.distance_nm);
            const double roll = std::clamp(s.roll_deg, -kCueReach, kCueReach) * kRadians;
            const double push = fmtest::roll_to(now, now.roll + roll);
            controls.roll = std::copysign(kBreakout + (1.0 - kBreakout) * std::abs(push), push);
            controls.pitch = fmtest::pitch_for_altitude(now, kAltitude);
            controls.throttle = std::clamp(0.6 + (kSpeed - now.tas) * 0.02, 0.0, 1.0);
            jet.step(controls, ground, air);
        }
        farthest = std::max(farthest, closest);
        latest_turn = std::max(latest_turn, std::abs(bank_near));
    }
    CHECK(farthest < 0.2);
    CHECK(latest_turn < 2.0);  // 0.3, but for the last leg: ten miles after a sharp turn
}

VIPER_TEST("route: a file with an error says where, one without steerpoints too") {
    const std::filesystem::path folder = std::filesystem::path{VIPER_DATA_DIR} / "routes";
    std::string error;
    const auto route = mission::load_route(folder / "ranges.route", error);
    CHECK(route.has_value() && route->size() == 14 && error.empty());
    CHECK(!mission::load_route(folder / "none.route", error).has_value());
    CHECK(error.starts_with("cannot open "));

    const std::filesystem::path file =
        std::filesystem::temp_directory_path() / "viper_test_steering.route";
    const auto load = [&](const char* text) {
        std::ofstream{file} << text;
        const bool good = mission::load_route(file, error).has_value();
        std::filesystem::remove(file);
        return good;
    };
    CHECK(!load("# nothing\n"));
    CHECK(error == file.string() + ": no steerpoint in it");
    CHECK(!load("steerpoint 36 -115 alt=1\nsteerpoint 36 -115\nsteerpoint\n"));
    CHECK(error.starts_with(file.string() + ":2: "));
    CHECK(error.find("\n" + file.string() + ":3: ") != std::string::npos);
}
