// Can the jet fly this route? The timetable says how fast each leg has to be, the flight
// model what that takes.
#pragma once

#include <viper/flight/flight.hpp>
#include <viper/fm/f16_data.hpp>
#include <viper/fm/level_speed.hpp>
#include <viper/mission/route.hpp>
#include <viper/mission/timetable.hpp>

#include <memory>
#include <string>
#include <vector>

namespace viper::flight {

struct Remark {
    bool warning = false;  // cannot be flown like that; else only good to know
    std::string text;      // steerpoints are counted from 1
};

struct RouteCheck {
    mission::Timetable table;
    std::vector<fm::Needs> needs;  // one for each leg
    std::vector<Remark> remarks;
};

// When a flight begins, seconds of the day (UTC).
[[nodiscard]] double seconds_of_day(const Spawn& spawn) noexcept;

// `spawn` gives time, wind and stores of the flight. Not considered: fuel, turns, and the time
// it takes to change speed.
[[nodiscard]] RouteCheck check_route(const mission::Route& route, const Spawn& spawn,
                                     std::shared_ptr<const fm::F16Data> jet);

}  // namespace viper::flight
