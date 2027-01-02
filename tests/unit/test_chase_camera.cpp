// The view from behind another aircraft (apps/viper/chase_camera.hpp).
#include "chase_camera.hpp"
#include "test_harness.hpp"

#include <viper/flight/flight.hpp>
#include <viper/fm/f16.hpp>
#include <viper/sim/geo.hpp>

#include <array>
#include <cmath>
#include <cstdint>

namespace sim = viper::sim;
namespace fl = viper::flight;
using viper::app::ChaseCamera;
using viper::app::FreeCamera;
using Step = ChaseCamera::Step;

namespace {

constexpr double kLat = 36.2;
constexpr double kLon = -115.0;
constexpr double kDegree = 0.017453292519943295;

sim::EntityPose aircraft(std::uint64_t id, std::uint32_t kind, double heading_deg = 90.0) {
    sim::EntityPose e;
    e.id = id;
    e.kind = kind;
    e.ecef = sim::geo::to_ecef({sim::degrees(kLat), sim::degrees(kLon), sim::metres(3000.0)});
    e.attitude = viper::fm::attitude_from_euler(kLat * kDegree, kLon * kDegree,
                                                heading_deg * kDegree, 0.0, 0.0);
    return e;
}

bool near(double a, double b, double within) {
    return std::abs(a - b) < within;
}

}  // namespace

VIPER_TEST("chase camera: goes through the wingmen, then the bandit, and back to the cockpit") {
    // North, east and south tell them apart; the player and a missile are left out.
    const std::array all{aircraft(1, fl::kind::kF16), aircraft(2, fl::kind::kBandit, 0.0),
                         aircraft(3, 99), aircraft(4, fl::kind::kF16, 90.0),
                         aircraft(5, fl::kind::kF16, 180.0)};
    ChaseCamera chase;
    CHECK(!chase.on());
    const auto goes_through = [&](Step to, const std::array<double, 3>& headings) {
        for (const double heading : headings) {
            chase.step(all, 1, to);
            CHECK(chase.on());
            chase.follow(all, 0.016);
            CHECK(near(std::remainder(chase.camera().heading_deg - heading, 360.0), 0.0, 1e-6));
        }
        chase.step(all, 1, to);
        CHECK(!chase.on());
    };
    goes_through(Step::Next, {90.0, 180.0, 0.0});
    goes_through(Step::Previous, {0.0, 180.0, 90.0});
    chase.step({all.data(), 1}, 1, Step::Next);  // nobody but the player
    CHECK(!chase.on());
}

VIPER_TEST("chase camera: is behind and above, looks at the aircraft, and swings around it") {
    const std::array all{aircraft(4, fl::kind::kF16, 90.0)};
    const auto looks_past_by = [&](const FreeCamera& c) {
        const sim::geo::Geodetic g{sim::degrees(c.lat_deg), sim::degrees(c.lon_deg),
                                   sim::metres(c.alt_ft * 0.3048 - 30.0)};
        const sim::geo::NedFrame ned = sim::geo::ned_frame(g.latitude, g.longitude);
        const double yaw = c.heading_deg * kDegree;
        const double pitch = c.pitch_deg * kDegree;
        const sim::Vec3 ahead =
            (ned.north * std::cos(yaw) + ned.east * std::sin(yaw)) * std::cos(pitch) -
            ned.down * std::sin(pitch);
        return sim::norm(sim::cross(all[0].ecef - sim::geo::to_ecef(g), ahead));
    };
    ChaseCamera chase;
    chase.step(all, 1, Step::Next);
    chase.follow(all, 0.016);
    CHECK(chase.camera().lon_deg < kLon && near(chase.camera().lat_deg, kLat, 1e-6));
    CHECK(chase.camera().alt_ft > 3030.0 / 0.3048);
    CHECK(looks_past_by(chase.camera()) < 0.01);

    chase.orbit(300.0, 50.0);  // a quarter of the way round
    chase.zoom(-3.0);
    chase.follow(all, 0.016);
    CHECK(near(chase.camera().lon_deg, kLon, 1e-6));
    CHECK(looks_past_by(chase.camera()) < 0.01);
}

VIPER_TEST("chase camera: watches the player's own wreck, and goes on to the others from there") {
    const std::array all{aircraft(1, fl::kind::kF16, 0.0), aircraft(4, fl::kind::kF16, 90.0)};
    ChaseCamera chase;
    chase.watch(1);
    chase.follow(all, 0.016);
    CHECK(chase.on() && near(std::remainder(chase.camera().heading_deg, 360.0), 0.0, 1e-6));
    chase.step(all, 1, Step::Next);
    chase.follow(all, 0.016);
    CHECK(chase.on() && near(chase.camera().heading_deg, 90.0, 1e-6));
}

VIPER_TEST("chase camera: turns after the aircraft, and stops when it is gone") {
    std::array all{aircraft(4, fl::kind::kF16, 350.0)};
    ChaseCamera chase;
    chase.step(all, 1, Step::Next);
    chase.follow(all, 0.016);
    all[0] = aircraft(4, fl::kind::kF16, 20.0);
    chase.follow(all, 0.1);
    const double turned = std::remainder(chase.camera().heading_deg - 350.0, 360.0);
    CHECK(turned > 1.0 && turned < 15.0);  // the short way, and not at once
    chase.follow(all, 10.0);
    CHECK(near(std::remainder(chase.camera().heading_deg - 20.0, 360.0), 0.0, 0.01));
    chase.follow({}, 0.016);
    CHECK(!chase.on());
}
