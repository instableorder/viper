#include "departures.hpp"

#include <viper/flight/route_check.hpp>
#include <viper/fm/f16.hpp>
#include <viper/map/projection.hpp>
#include <viper/mission/timetable.hpp>
#include <viper/sim/sun.hpp>
#include <viper/sim/units.hpp>

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstddef>
#include <format>
#include <numbers>
#include <string>
#include <string_view>
#include <utility>

namespace viper::app {

namespace {

constexpr double kFoot = 0.3048;            // m
constexpr double kKnot = 1852.0 / 3600.0;   // m/s
constexpr double kUsualUndulation = -30.0;  // m, around Nellis
constexpr double kDegree = std::numbers::pi / 180.0;

void set_undulation(fight::Start& start, const terrain::EnvironmentService* ground) {
    if (ground != nullptr) {
        start.geoid_undulation = ground->geoid_undulation(sim::degrees(start.spawn.lat_deg),
                                                          sim::degrees(start.spawn.lon_deg));
    }
}

// So many nautical miles away in this direction. On a sphere: near enough for the map.
map::Position away(const map::Position& from, double bearing_deg, double miles) {
    const double arc = miles / 60.0 * kDegree;
    const double bearing = bearing_deg * kDegree;
    const double lat = from.lat_deg * kDegree;
    const double there = std::asin(std::sin(lat) * std::cos(arc) +
                                   std::cos(lat) * std::sin(arc) * std::cos(bearing));
    const double east = std::atan2(std::sin(bearing) * std::sin(arc) * std::cos(lat),
                                   std::cos(arc) - std::sin(lat) * std::sin(there));
    return {there / kDegree, from.lon_deg + east / kDegree};
}

// The part of the map that has all of its marks, its route and Nellis on it, with some room around
// them, and is no narrower than `kLeast`.
map::Box part_with(const ui::MapContent& content, double room_above) {
    constexpr double kLeast = 50.0;  // nautical miles
    constexpr double kRoomBeside = 14.0;
    constexpr map::Position kNellis{36.236, -115.034};
    map::Box box{kNellis.lat_deg, kNellis.lat_deg, kNellis.lon_deg, kNellis.lon_deg};
    const auto include = [&box](const map::Position& at) {
        box.south = std::min(box.south, at.lat_deg);
        box.north = std::max(box.north, at.lat_deg);
        box.west = std::min(box.west, at.lon_deg);
        box.east = std::max(box.east, at.lon_deg);
    };
    for (const ui::MapMark& m : content.marks) {
        include(m.at);
    }
    for (const ui::MapWaypoint& w : content.route) {
        include(w.at);
    }
    const auto widen = [](double& low, double& high, double miles_per_degree, double room) {
        const double miles = (high - low) * miles_per_degree;
        const double more = std::max(room, (kLeast - miles) * 0.5) / miles_per_degree;
        low -= more;
        high += more;
    };
    widen(box.south, box.north, 60.0, room_above);
    widen(box.west, box.east, 60.0 * std::cos(kNellis.lat_deg * kDegree), kRoomBeside);
    return box;
}

ui::MapContent on_the_map(const fight::Start& start, const char* where) {
    const map::Position jet{start.spawn.lat_deg, start.spawn.lon_deg};
    ui::MapContent content;
    content.marks.push_back({"start", jet, start.spawn.heading_deg, "Start", where});
    if (start.bandit) {
        const double bearing =
            std::fmod(start.spawn.heading_deg + start.bandit->bearing_deg + 360.0, 360.0);
        const map::Position bandit = away(jet, bearing, start.bandit->range_nm);
        content.marks.push_back(
            {"bandit", bandit, 0.0, "Bandit",
             std::format("{:03.0f}\u00b0 / {:.0f} NM", bearing, start.bandit->range_nm)});
        content.courses.push_back({jet, bandit});
    }
    content.route = waypoints(start.route);
    content.part = part_with(content, 13.0);
    return content;
}

std::string_view what_it_does(flight::BanditBehaviour behaviour) {
    switch (behaviour) {
        case flight::BanditBehaviour::Straight: return "It flies straight on.";
        case flight::BanditBehaviour::Weave: return "It weaves, but does not fight back.";
        case flight::BanditBehaviour::Fight: break;
    }
    return "It fights back.";
}

// What the menu says about a flight and cannot be read from its start.
struct Words {
    const char* icon;
    const char* callsign;
    const char* mission;
    const char* place;
    const char* detail;
    const char* where;  // on the map, beside the jet
    std::string brief;
};

}  // namespace

std::string stores_text(const std::array<fm::Store, fm::kStations>& loadout) {
    std::string text;
    for (std::size_t k = 1; k < fm::kStoreKinds; ++k) {
        const auto store = static_cast<fm::Store>(k);
        const auto count = std::ranges::count(loadout, store);
        if (count > 0) {
            std::string name{fm::store_name(store)};
            name.front() =
                static_cast<char>(std::toupper(static_cast<unsigned char>(name.front())));
            text += std::format("{}{} {}", text.empty() ? "" : ", ", count, name);
        }
    }
    return text.empty() ? "Clean" : text;
}

std::string wind_text(const flight::Spawn& spawn) {
    return spawn.wind_kt > 0.0 ? std::format("{:03.0f}/{:.0f}", spawn.wind_from_deg, spawn.wind_kt)
                               : "Calm";
}

map::Box part_around(const std::vector<ui::MapWaypoint>& route) {
    ui::MapContent content;
    content.route = route;
    constexpr double kLittle = 5.0;  // or a wide map shows what is beyond the theatre
    return part_with(content, kLittle);
}

std::vector<ui::MapWaypoint> waypoints(const mission::Route& route) {
    using Kind = mission::Steerpoint::Kind;
    using Sign = ui::MapWaypoint::Sign;
    std::vector<ui::MapWaypoint> out;
    for (const mission::Steerpoint& s : route) {
        ui::MapWaypoint w;
        w.at = {s.lat_deg, s.lon_deg};
        w.label = std::to_string(out.size() + 1);
        if (s.kind == Kind::Initial) {
            w.sign = Sign::Square;
            w.label += " IP";
        } else if (s.kind == Kind::Target) {
            w.sign = Sign::Triangle;
            w.label += " TGT";
        }
        out.push_back(std::move(w));
    }
    return out;
}

void begin_in_the_air(fight::Start& start, const AirStart& place,
                      const terrain::EnvironmentService* ground) {
    const auto& [lat_deg, lon_deg, altitude_ft, heading_deg, knots] = place;
    start.spawn.lat_deg = lat_deg;
    start.spawn.lon_deg = lon_deg;
    start.spawn.heading_deg = heading_deg;
    set_undulation(start, ground);
    start.spawn.altitude =
        altitude_ft * kFoot + (ground != nullptr ? start.geoid_undulation : kUsualUndulation);
    start.spawn.tas = knots * kKnot;
}

// FAA: threshold 36-13.601667N 115-02.808167W, far end 36-14.854833N 115-01.450000W.
void begin_on_the_runway(fight::Start& start, const terrain::EnvironmentService* ground) {
    constexpr double kLat0 = 36.0 + 13.601667 / 60.0, kLon0 = -(115.0 + 2.808167 / 60.0);
    constexpr double kLat1 = 36.0 + 14.854833 / 60.0, kLon1 = -(115.0 + 1.450000 / 60.0);
    const double north = (kLat1 - kLat0) * 111'000.0;
    const double east = (kLon1 - kLon0) * 111'000.0 * std::cos(kLat0 * kDegree);
    const double length = std::hypot(north, east);
    start.spawn.heading_deg = std::atan2(east, north) / kDegree;
    start.spawn.lat_deg = kLat0 + (kLat1 - kLat0) * 100.0 / length;
    start.spawn.lon_deg = kLon0 + (kLon1 - kLon0) * 100.0 / length;
    if (ground != nullptr) {
        start.spawn.elevation =
            ground->height(sim::degrees(start.spawn.lat_deg), sim::degrees(start.spawn.lon_deg));
    }
    start.spawn.altitude = 0.0;
    start.spawn.tas = 0.0;
    set_undulation(start, ground);
}

std::vector<Departure> departures(const fight::Start& common, const fight::Setup& bandit,
                                  const terrain::EnvironmentService* ground) {
    fight::Start local = common;
    local.bandit.reset();
    begin_on_the_runway(local, ground);
    fight::Start ranges = local;
    begin_in_the_air(ranges, kNorthRanges, ground);
    fight::Start intercept = ranges;
    intercept.bandit = bandit;
    std::array<fm::Store, fm::kStations>& stores = intercept.spawn.loadout;
    if (std::ranges::count(stores, fm::Store::kNone) == std::ssize(stores)) {
        stores[1] = stores[7] = fm::Store::kKestrel;
    }
    const std::string time = sim::utc_text(common.spawn.epoch_days).substr(11, 5);
    const auto departure = [&time](const fight::Start& start, Words words) -> Departure {
        return {{words.icon, time, words.callsign, words.mission, words.place, words.detail,
                 stores_text(start.spawn.loadout), wind_text(start.spawn), std::move(words.brief),
                 on_the_map(start, words.where)},
                start};
    };
    return {
        departure(local,
                  {.icon = "runway",
                   .callsign = "Viper 11",
                   .mission = "Local",
                   .place = "Runway 03L",
                   .detail = "engine running",
                   .where = "RWY 03L",
                   .brief = "Take off, look around, come back and land. The field is yours."}),
        departure(ranges,
                  {.icon = "air",
                   .callsign = "Viper 21",
                   .mission = "North ranges",
                   .place = "In the air",
                   .detail = "20,000 ft",
                   .where = "20,000",
                   .brief = "High over the ranges with nobody else around. Good for getting "
                            "to know the jet."}),
        departure(intercept,
                  {.icon = "intercept",
                   .callsign = "Viper 31",
                   .mission = "Intercept, 1 v 1",
                   .place = "In the air",
                   .detail = "20,000 ft",
                   .where = "20,000",
                   .brief = std::format("One bandit, {:.0f} miles away. {} Find it on the "
                                        "radar, close in and shoot.",
                                        bandit.range_nm, what_it_does(bandit.behaviour))}),
    };
}

mission::Plan first_plan(const fight::Start& common) {
    if (!common.route.empty()) {
        return {common.route, flight::conditions(common.spawn)};
    }
    constexpr double kFieldElevation = 1870.0;  // feet
    fight::Start start;
    begin_on_the_runway(start, nullptr);
    mission::Steerpoint nellis;
    nellis.lat_deg = std::round(start.spawn.lat_deg * 1e4) / 1e4;
    nellis.lon_deg = std::round(start.spawn.lon_deg * 1e4) / 1e4;
    nellis.altitude_ft = kFieldElevation;
    nellis.name = "NELLIS";
    return {{nellis}, flight::conditions(common.spawn)};
}

Departure planned_flight(const fight::Start& common, const mission::Plan& plan,
                         const std::optional<std::size_t>& at,
                         const terrain::EnvironmentService* ground) {
    const mission::Route& route = plan.route;
    fight::Start start = common;
    start.bandit.reset();
    start.route = route;
    // The planner takes no stores that are none.
    (void)flight::set_conditions(start.spawn, plan.flight);
    begin_on_the_runway(start, ground);
    std::string place = "Runway 03L";
    const double take_off = flight::seconds_of_day(start.spawn);
    double begins = 0.0;  // after the take-off
    if (at && *at > 0 && *at < route.size()) {
        const std::size_t i = *at;
        const mission::Timetable table = mission::timetable(route, take_off);
        const mission::Leg& leg = table.legs[std::min(i, table.legs.size() - 1)];
        const mission::Steerpoint& s = route[i];
        // Something the jet can hold, and clear of the ground, whatever the plan says.
        constexpr double kSlowest = 250.0;  // knots, both
        constexpr double kFastest = 600.0;
        constexpr double kClear = 1000.0;  // feet
        const double head_wind =
            start.spawn.wind_kt *
            std::cos((start.spawn.wind_from_deg - leg.way.course_deg) * kDegree);
        const double below =
            ground != nullptr
                ? ground->elevation_msl(sim::degrees(s.lat_deg), sim::degrees(s.lon_deg)) / kFoot
                : 0.0;
        begin_in_the_air(
            start,
            {s.lat_deg, s.lon_deg, std::max(s.altitude_ft, below + kClear), leg.way.course_deg,
             std::clamp(leg.speed_kt + head_wind, kSlowest, kFastest)},
            ground);
        begins = table.legs[i - 1].arrival_s;
        start.spawn.epoch_days += begins / 86'400.0;
        start.flown_s = begins;
        start.steerpoint = static_cast<int>(std::min(i + 2, route.size()));
        place = std::format("In the air at {}{}{}", i + 1, s.name.empty() ? "" : " ", s.name);
    }
    ScheduledFlight line;
    line.icon = start.steerpoint ? "air" : "runway";
    line.time = mission::clock_text(take_off + begins).substr(0, 5);
    line.callsign = "Your plan";
    line.mission = std::format("{} steerpoint{}", route.size(), route.size() == 1 ? "" : "s");
    line.place = std::move(place);
    line.detail = line.time + " Z";
    line.stores = stores_text(start.spawn.loadout);
    line.wind = wind_text(start.spawn);
    return {std::move(line), std::move(start)};
}

}  // namespace viper::app
