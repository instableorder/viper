// The flights of the main menu, as they begin.
#include "departures.hpp"
#include "test_harness.hpp"

#include <viper/fight/flight_world.hpp>
#include <viper/flight/flight.hpp>
#include <viper/sim/geo.hpp>
#include <viper/sim/units.hpp>
#include <viper/sim/world.hpp>

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <utility>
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
    CHECK(viper::app::departures(common, fight::Setup{}, nullptr)[2].line.stores == "2 Kestrel");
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

VIPER_TEST("departures: the map shows the jet and the bandit where they are") {
    const std::filesystem::path data{VIPER_DATA_DIR};
    const fight::Setup bandit{.range_nm = 40.0, .bearing_deg = -35.0};
    const Departure d = viper::app::departures({}, bandit, nullptr)[2];
    sim::World world{1};
    fight::FlightWorld flying{world, data, nullptr};
    CHECK(flying.session.load_snapshot(world, fight::start_state(d.start, data, nullptr)).ok);
    const std::vector<sim::EntityPose> there = flying.session.entities(world);

    const viper::ui::MapContent& map = d.line.on_the_map;
    CHECK(map.marks.size() == 2);
    CHECK(map.courses.size() == 1);
    CHECK(map.marks[1].value == "325\u00b0 / 40 NM");
    for (const auto& [mark, kind] : {std::pair{map.marks[0], flight::kind::kF16},
                                     std::pair{map.marks[1], flight::kind::kBandit}}) {
        const auto entity = std::ranges::find(there, kind, &sim::EntityPose::kind);
        CHECK(entity != there.end());
        const sim::geo::Geodetic at = sim::geo::to_geodetic(entity->ecef);
        constexpr double kMiles = 60.0;  // per degree
        const double north = (sim::to_degrees(at.latitude) - mark.at.lat_deg) * kMiles;
        const double east = (sim::to_degrees(at.longitude) - mark.at.lon_deg) * kMiles * 0.8;
        CHECK(std::hypot(north, east) < 0.3);
        CHECK(mark.at.lat_deg > map.part.south && mark.at.lat_deg < map.part.north);
        CHECK(mark.at.lon_deg > map.part.west && mark.at.lon_deg < map.part.east);
    }
}
