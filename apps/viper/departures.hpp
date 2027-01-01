// The flights that the main menu offers, and the places where a flight can begin.
#pragma once

#include "menu.hpp"

#include <viper/fight/fight.hpp>
#include <viper/fight/flight_world.hpp>
#include <viper/map/projection.hpp>
#include <viper/mission/plan.hpp>
#include <viper/mission/route.hpp>
#include <viper/terrain/service.hpp>
#include <viper/ui/map_element.hpp>

#include <array>
#include <cstddef>
#include <optional>
#include <string>
#include <vector>

namespace viper::app {

// As --air: latitude and longitude in degrees, feet above the sea, heading in
// degrees, knots of true airspeed.
using AirStart = std::array<double, 5>;

// Over the ranges north of Nellis, heading north.
inline constexpr AirStart kNorthRanges{36.75, -115.45, 20000.0, 0.0, 400.0};

// Both leave the rest of `start` as it is. `ground`: null without terrain.
void begin_in_the_air(fight::Start& start, const AirStart& place,
                      const terrain::EnvironmentService* ground);
// Nellis, runway 03L, 100 m in from the threshold.
void begin_on_the_runway(fight::Start& start, const terrain::EnvironmentService* ground);

// A route as the maps show it: "1", "8 IP", "9 TGT".
[[nodiscard]] std::vector<ui::MapWaypoint> waypoints(const mission::Route& route);

// The part of the map that has all of these on it, and Nellis, with some room around them.
[[nodiscard]] map::Box part_around(const std::vector<ui::MapWaypoint>& route);

// "2 Kestrel, 2 Tank370", or "Clean"; "310/20", or "Calm".
[[nodiscard]] std::string stores_text(const std::array<fm::Store, fm::kStations>& loadout);
[[nodiscard]] std::string wind_text(const flight::Spawn& spawn);

struct Departure {
    ScheduledFlight line;
    fight::Start start;
};

// `common` has what holds for all of them: seed, time, wind and stores. Where it
// begins and whom it meets does not count. The route is the same for all. Without stores the
// intercept gets two Kestrels.
[[nodiscard]] std::vector<Departure> departures(const fight::Start& common,
                                                const fight::Setup& bandit,
                                                const terrain::EnvironmentService* ground);

// What the planner begins with: the route of `common`, or Nellis alone, with its time, wind and
// stores.
[[nodiscard]] mission::Plan first_plan(const fight::Start& common);

// The flight of a plan; the rest as `common` has it. It begins on the runway, or in the air at
// steerpoint `at`, counted from 0, when the plan has one there, flying to the next one.
[[nodiscard]] Departure planned_flight(const fight::Start& common, const mission::Plan& plan,
                                       const std::optional<std::size_t>& at,
                                       const terrain::EnvironmentService* ground);

}  // namespace viper::app
