// The flights that the main menu offers, and the places where a flight can begin.
#pragma once

#include "menu.hpp"

#include <viper/fight/fight.hpp>
#include <viper/fight/flight_world.hpp>
#include <viper/mission/route.hpp>
#include <viper/terrain/service.hpp>
#include <viper/ui/map_element.hpp>

#include <array>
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

}  // namespace viper::app
