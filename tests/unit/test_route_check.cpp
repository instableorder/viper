// Whether the jet can fly a route: the speeds that the flight model says it holds, held in
// the flight model, and what the check of a route makes of them.
#include "../fm/pilot.hpp"
#include "test_harness.hpp"

#include <viper/flight/route_check.hpp>
#include <viper/fm/f16.hpp>
#include <viper/fm/f16_data.hpp>
#include <viper/fm/level_speed.hpp>
#include <viper/mission/route.hpp>

#include <algorithm>
#include <array>
#include <memory>
#include <string>
#include <string_view>
#include <vector>

namespace flight = viper::flight;
namespace fm = viper::fm;
namespace mission = viper::mission;
using fm::Needs;
using viper::fmtest::kKt;

namespace {

constexpr double kFt = 0.3048;

const std::shared_ptr<const fm::F16Data>& data() {
    static const std::shared_ptr<const fm::F16Data> loaded =
        fm::F16Data::load(viper::fmtest::data_fm());
    return loaded;
}

std::array<fm::Store, fm::kStations> two_kestrels() {
    std::array<fm::Store, fm::kStations> stores{};
    stores[1] = stores[7] = fm::Store::kKestrel;
    return stores;
}

// Level at this throttle for a minute, from this speed; the speed then, knots.
double speed_after_a_minute(double altitude, double knots, double throttle,
                            const std::array<fm::Store, fm::kStations>& stores) {
    fm::F16 jet{data()};
    jet.set_loadout(stores);
    const fm::Atmosphere air;
    CHECK(jet.place_in_air(viper::fmtest::kNellisLat, viper::fmtest::kNellisLon, altitude, 0.0,
                           knots * kKt, air, 0.7));
    const fm::FlatTerrain ground{viper::fmtest::kNellisElevation};
    fm::Controls controls;
    controls.throttle = throttle;
    controls.gear_down = false;
    fm::FlightData now = jet.flight_data(air);
    for (int i = 0; i < 60 * 400; ++i) {
        controls.pitch = viper::fmtest::pitch_for_altitude(now, altitude);
        controls.roll = viper::fmtest::roll_to(now, 0.0);
        jet.step(controls, ground, air);
        now = jet.flight_data(air);
    }
    CHECK(std::abs(now.altitude - altitude) < 100.0);
    return now.tas / kKt;
}

// Out and back over the ranges, at 20,000 ft, about 40 nautical miles each.
mission::Route route_with(std::string_view last) {
    mission::Plan plan;
    std::vector<mission::RouteError> errors;
    CHECK(
        mission::parse_plan("steerpoint 36.5 -115.0 alt=20000\n"
                            "steerpoint 37.1667 -115.0 alt=20000\n"
                            "steerpoint 37.1667 -115.84 alt=20000 " +
                                std::string{last} + "\nsteerpoint 36.5 -115.84 alt=20000\n",
                            plan, errors));
    return plan.route;
}

flight::RouteCheck check(const mission::Route& route, const flight::Spawn& spawn = {}) {
    return flight::check_route(route, spawn, data());
}

bool says(const flight::RouteCheck& c, bool warning, std::string_view text) {
    return std::ranges::any_of(c.remarks, [&](const flight::Remark& r) {
        return r.warning == warning && r.text.find(text) != std::string::npos;
    });
}

}  // namespace

VIPER_TEST("route check: the jet holds the speeds that it is said to hold") {
    std::array<fm::Store, fm::kStations> loaded = two_kestrels();
    loaded[3] = loaded[5] = fm::Store::kTank370;
    double clean_at_20 = 0.0;
    for (const auto& stores : {std::array<fm::Store, fm::kStations>{}, loaded}) {
        fm::LevelSpeed speeds{data(), stores};
        for (const double feet : {5'000.0, 20'000.0, 30'000.0}) {
            const double altitude = feet * kFt;
            double fastest = 400.0;
            while (speeds.needs(altitude, (fastest + 5.0) * kKt) == Needs::Military) {
                fastest += 5.0;
            }
            const double mil =
                speed_after_a_minute(altitude, fastest, fm::F16Engine::kMilitaryThrottle, stores);
            CHECK(mil > fastest - 3.0);
            CHECK(mil < fastest + 10.0);
            if (feet == 20'000.0) {
                CHECK(clean_at_20 == 0.0 || fastest < clean_at_20 - 5.0);
                clean_at_20 = fastest;
            }
            CHECK(speeds.needs(altitude, 1100.0 * kKt) == Needs::TooFast);
            CHECK(speeds.needs(altitude, 110.0 * kKt) == Needs::TooSlow);
        }
    }
    fm::LevelSpeed speeds{data(), {}};
    CHECK(speeds.needs(6000.0, 420.0 * kKt, 0.05) == Needs::Military);
    CHECK(speeds.needs(6000.0, 420.0 * kKt, 1.2) == Needs::TooSteep);
}

VIPER_TEST("route check: a time over a steerpoint is fine, takes afterburner, or cannot be met") {
    // 80 nautical miles after 18:30.
    const flight::RouteCheck fine = check(route_with("time=18:40"));
    CHECK(fine.remarks.empty());
    CHECK(fine.needs.size() == 3);

    const flight::RouteCheck burner = check(route_with("time=18:36"));
    CHECK(says(burner, false, "1 to 3: "));
    CHECK(says(burner, false, "afterburner"));
    CHECK(burner.needs[0] == Needs::Afterburner);
    CHECK(burner.needs[2] == Needs::Military);

    const flight::RouteCheck fast = check(route_with("time=18:34"));
    CHECK(fast.needs[1] == Needs::TooFast);
    CHECK(says(fast, true, "too fast"));
    CHECK(says(fast, false, "the earliest at 3: 18:37:"));
    CHECK(says(fast, false, "18:35:"));

    CHECK(says(check(route_with("time=19:30")), true, "too slow"));
    CHECK(says(check(route_with("time=18:20")), true, "too late"));
}

VIPER_TEST("route check: the earliest time it names can be flown") {
    const flight::RouteCheck fast = check(route_with("time=18:34"));
    const auto remark = std::ranges::find_if(
        fast.remarks, [](const flight::Remark& r) { return r.text.starts_with("the earliest"); });
    CHECK(remark != fast.remarks.end());
    const std::string military = remark->text.substr(remark->text.find(": ") + 2, 8);
    CHECK(check(route_with("time=" + military)).remarks.empty());
}

VIPER_TEST("route check: wind and stores count, a slow landing does not") {
    // Due north at 600 knots over the ground: with 100 knots on the nose it is 700 in the air.
    mission::Route north = route_with("");
    north[1].speed_kt = 600.0;
    CHECK(check(north).remarks.empty());
    flight::Spawn windy;
    windy.wind_from_deg = 0.0;
    windy.wind_kt = 100.0;
    CHECK(check(north, windy).needs[0] == Needs::Afterburner);

    flight::Spawn loaded;
    loaded.loadout = two_kestrels();
    CHECK(check(north, loaded).needs.size() == 3);

    mission::Route landing = route_with("");
    landing[3].speed_kt = 150.0;
    CHECK(check(landing).remarks.empty());
    landing[2].speed_kt = 150.0;
    CHECK(says(check(landing), true, "2 to 3: 150 knots is too slow"));

    // Two steerpoints on one place, and a wall.
    mission::Route odd = route_with("");
    odd[1] = odd[0];
    odd[2].lat_deg = 36.5;
    odd[2].lon_deg = -115.02;
    odd[2].altitude_ft = 45'000.0;
    const flight::RouteCheck wall = check(odd);
    CHECK(wall.needs[0] == Needs::Military);
    CHECK(says(wall, true, "2 to 3: "));
    CHECK(check({}).needs.empty());
}

VIPER_TEST("route check: a plan says what a flight begins with, and keeps the rest") {
    flight::Spawn spawn;
    spawn.loadout = two_kestrels();
    spawn.wind_kt = 7.0;
    const double day = spawn.epoch_days;
    const mission::Flight before = flight::conditions(spawn);
    CHECK(flight::set_conditions(spawn, {}).empty());
    CHECK(flight::conditions(spawn) == before && spawn.epoch_days == day);

    CHECK(flight::set_conditions(spawn, {.takeoff_s = 6 * 3600,
                                         .wind = mission::Wind{310.0, 20.0},
                                         .stores = "-,-,-,tank370,-,tank370,-,-,-"})
              .empty());
    CHECK(flight::seconds_of_day(spawn) == 6.0 * 3600.0);
    CHECK(std::floor(spawn.epoch_days + 0.5) == std::floor(day + 0.5));
    CHECK(spawn.loadout[3] == fm::Store::kTank370 && spawn.loadout[1] == fm::Store::kNone);
    CHECK(flight::set_conditions(spawn, before).empty());
    CHECK(flight::conditions(spawn) == before);
    CHECK(
        !flight::set_conditions(spawn, {.takeoff_s = {}, .wind = {}, .stores = "tank370"}).empty());
    CHECK(flight::conditions(spawn) == before);
}
