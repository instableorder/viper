// When a jet is a wreck (viper/flight/crash.hpp), and what becomes of it.
#include "test_harness.hpp"

#include <viper/ai/pilot.hpp>
#include <viper/fight/flight_world.hpp>
#include <viper/flight/crash.hpp>
#include <viper/flight/flight.hpp>
#include <viper/fm/f16.hpp>
#include <viper/sim/geo.hpp>
#include <viper/sim/ground.hpp>
#include <viper/sim/snapshot.hpp>
#include <viper/sim/world.hpp>
#include <viper/world/components.hpp>

#include <cmath>
#include <filesystem>

namespace fi = viper::fight;
namespace fl = viper::flight;
namespace sim = viper::sim;
namespace wd = viper::world;

namespace {

constexpr double kDegree = 0.017453292519943295;
constexpr double kLat = 36.2;
constexpr double kLon = -115.0;
constexpr double kElevation = 570.0;

struct Game {
    sim::World world{5};
    fi::FlightWorld flying{world, std::filesystem::path(VIPER_DATA_DIR), nullptr};

    explicit Game(double height) {
        fl::Spawn spawn;
        spawn.altitude = kElevation + height;
        spawn.tas = 200.0;
        flying.session.flight.populate(world, spawn);
    }
    void stick(std::size_t axis, double value) {
        CHECK(world.submit(
            {world.tick(), fl::command::kAxis, static_cast<std::uint32_t>(axis), value}));
    }
    void run(double seconds) {
        world.run_until(world.tick() +
                        static_cast<sim::Tick>(seconds * static_cast<double>(sim::kBaseRateHz)));
    }
    [[nodiscard]] fl::JetView player() const { return flying.session.flight.view(world); }
    [[nodiscard]] double height(sim::Entity jet) const {
        return flying.session.environment.height_above_ground(
            world.ecs().get<wd::Kinematics>(jet).ecef);
    }
};

}  // namespace

VIPER_TEST("crash: a rough landing is none, a hard one is, and so is the hull on the ground") {
    const fl::CrashData d = fl::CrashData::load(std::filesystem::path(VIPER_DATA_DIR) / "fm" /
                                                "estimated" / "f16_crash.csv");
    const sim::FlatGround ground{kElevation};
    const sim::geo::NedFrame ned =
        sim::geo::ned_frame(sim::radians(kLat * kDegree), sim::radians(kLon * kDegree));
    const auto hits = [&](double height, double pitch, double roll, double sink, bool gear,
                          bool touches) {
        const sim::Vec3 at =
            sim::geo::to_ecef({sim::radians(kLat * kDegree), sim::radians(kLon * kDegree),
                               sim::metres(kElevation + height)});
        const sim::Quat attitude = viper::fm::attitude_from_euler(
            kLat * kDegree, kLon * kDegree, 0.0, pitch * kDegree, roll * kDegree);
        return fl::crashes(at, ned.north * 70.0 + ned.down * sink, attitude, gear, touches, ground,
                           d);
    };
    CHECK(!hits(1.9, 13.0, 0.0, 1.5, true, true));
    CHECK(!hits(1.9, 13.0, 0.0, 4.0, true, true));  // no flare
    CHECK(hits(1.9, 13.0, 0.0, 7.0, true, true));
    CHECK(!hits(1.9, 17.0, 0.0, 0.0, true, false));  // the tail scrapes
    CHECK(!hits(1.8, 0.0, 23.0, 0.0, true, false));  // leans in a wind from the side
    CHECK(hits(1.8, 0.0, 40.0, 0.0, true, false));
    CHECK(hits(1.5, 0.0, 180.0, 0.0, true, false));
    CHECK(hits(0.9, 2.0, 0.0, 0.5, false, false));  // on its belly
    CHECK(!hits(1.5, 2.0, 0.0, 30.0, false, false));
    CHECK(!hits(50.0, -60.0, 0.0, 200.0, false, false));
}

VIPER_TEST("crash: who flies into the ground stays there, also after a load") {
    Game game(300.0);
    game.stick(fl::axis::kPitch, -0.6);
    game.run(20.0);
    const fl::JetView wreck = game.player();
    CHECK(wreck.dead && wreck.crashed && sim::norm(wreck.velocity) == 0.0);
    const sim::Entity jet = game.world.ecs().find(wreck.id);
    CHECK(game.height(jet) > 0.0 && game.height(jet) < 12.0);
    CHECK(fl::Flight::wrecks(game.world).size() == 1);

    Game saved(300.0);
    CHECK(saved.flying.session.load_snapshot(saved.world, sim::save_snapshot(game.world)).ok);
    game.stick(fl::axis::kThrottle, 1.0);
    saved.stick(fl::axis::kThrottle, 1.0);
    game.run(5.0);
    saved.run(5.0);
    CHECK(saved.world.state_hash() == game.world.state_hash());
    CHECK(saved.player().crashed && saved.player().ecef == wreck.ecef);
}

VIPER_TEST("crash: who is shot down falls, and the AI pilot in it does nothing more") {
    Game game(5000.0);
    fl::Spawn spawn;
    spawn.altitude = 3000.0;
    spawn.tas = 200.0;
    spawn.lat_deg = 36.5;
    const sim::Entity jet = game.flying.pilots.spawn(game.world, spawn);
    game.run(5.0);
    CHECK(game.height(jet) > 2000.0);
    game.world.ecs().get<wd::Health>(jet).dead = 1;
    game.run(10.0);
    CHECK(!game.world.ecs().has<fl::Crashed>(jet));
    CHECK(game.world.ecs().get<wd::Kinematics>(jet).velocity != sim::Vec3{});
    game.run(110.0);
    CHECK(game.world.ecs().has<fl::Crashed>(jet));
    CHECK(!game.player().dead);
}

VIPER_TEST("crash: a jet on the runway is none") {
    sim::World world{5};
    fi::FlightWorld flying{world, std::filesystem::path(VIPER_DATA_DIR), nullptr};
    flying.session.flight.populate(world, {});
    world.run_until(sim::Tick{10} * sim::kBaseRateHz);
    CHECK(!flying.session.flight.view(world).dead && fl::Flight::wrecks(world).empty());
}
