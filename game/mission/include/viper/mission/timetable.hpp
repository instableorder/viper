// The way from steerpoint to steerpoint: straight, at one speed over the ground each.
//
// A leg has the speed that its steerpoint gives. Where a steerpoint has a time, the legs
// since the last time (or the beginning) that have no speed of their own share the one
// that meets it. All others are flown at kUsualSpeed.
#pragma once

#include <viper/mission/route.hpp>

#include <cstddef>
#include <vector>

namespace viper::mission {

inline constexpr double kUsualSpeed = 420.0;  // knots over the ground

// From one place to another at sea level.
struct Way {
    double course_deg = 0.0;  // true, at the beginning
    double distance_nm = 0.0;
};
[[nodiscard]] Way way_between(const Steerpoint& from, const Steerpoint& to) noexcept;

struct Leg {
    Way way;
    double speed_kt = kUsualSpeed;  // over the ground
    double arrival_s = 0.0;         // since the beginning of the route
};

// The legs up to a steerpoint with a time, from the one with the time before it.
struct Span {
    std::size_t first = 0;  // of its legs
    std::size_t last = 0;   // the leg to the steerpoint with the time
    double wanted_s = 0.0;  // since the beginning; before it if negative
    bool shared = false;    // it has legs without a speed of their own
    // How much too late, or early if negative, one is at the speeds there are. 0 if they could
    // be chosen so that the time fits.
    double late_s = 0.0;
};

struct Timetable {
    std::vector<Leg> legs;  // legs[i] leads from steerpoint i to i + 1
    std::vector<Span> spans;
};

// `begin_s`: when the route begins, seconds of the day. A steerpoint's time is the one closest
// to that, so a route may go on past midnight.
[[nodiscard]] Timetable timetable(const Route& route, double begin_s);

// The route with the speed of every leg in the steerpoint it leads to, as the timetable has it.
[[nodiscard]] Route with_speeds(Route route, double begin_s);

}  // namespace viper::mission
