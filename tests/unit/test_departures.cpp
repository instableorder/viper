// The flights of the main menu, as they begin.
#include "departures.hpp"
#include "test_harness.hpp"

#include <viper/fight/flight_world.hpp>
#include <viper/flight/flight.hpp>
#include <viper/sim/world.hpp>

#include <algorithm>
#include <filesystem>
#include <vector>

namespace fight = viper::fight;
namespace flight = viper::flight;
namespace fm = viper::fm;
namespace sim = viper::sim;
using viper::app::Departure;

VIPER_TEST("departures: every flight of the menu can begin") {
    const std::filesystem::path data{VIPER_DATA_DIR};
    fight::Start common;
    common.spawn.wind_from_deg = 230.0;
    common.spawn.wind_kt = 25.0;
    const std::vector<Departure> all = viper::app::departures(common, fight::Setup{}, nullptr);
    CHECK(all.size() == 3);
    for (const Departure& d : all) {
        CHECK(d.start.spawn.wind_kt == 25.0);
        sim::World world{1};
        fight::FlightWorld flying{world, data, nullptr};
        CHECK(flying.session.load_snapshot(world, fight::start_state(d.start, data, nullptr)).ok);
        const std::vector<sim::EntityPose> there = flying.session.entities(world);
        const auto bandits =
            std::ranges::count(there, flight::kind::kBandit, &sim::EntityPose::kind);
        CHECK(bandits == (d.start.bandit ? 1 : 0));
    }
    CHECK(all[0].start.spawn.altitude == 0.0);  // on the ground
    CHECK(all[1].start.spawn.altitude > 6000.0);
    CHECK(all[2].start.bandit.has_value());
}

VIPER_TEST("departures: the stores of the command line replace those of the intercept") {
    fight::Start common;
    const auto stores = [&] {
        return viper::app::departures(common, fight::Setup{}, nullptr)[2].start.spawn.loadout;
    };
    CHECK(std::ranges::count(stores(), fm::Store::kKestrel) == 2);
    common.spawn.loadout[4] = fm::Store::kTank370;
    CHECK(stores() == common.spawn.loadout);
}

VIPER_TEST("departures: a flight begun in the air with a bandit leaves nothing behind") {
    fight::Start common;
    viper::app::begin_in_the_air(common, viper::app::kNorthRanges, nullptr);
    common.bandit = fight::Setup{};
    const std::vector<Departure> all = viper::app::departures(common, fight::Setup{}, nullptr);
    CHECK(all[0].start.spawn.altitude == 0.0);
    CHECK(all[0].start.spawn.tas == 0.0);
    CHECK(!all[0].start.bandit);
    CHECK(!all[1].start.bandit);
}
