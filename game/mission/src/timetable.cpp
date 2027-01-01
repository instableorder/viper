#include <viper/core/dmath.hpp>
#include <viper/mission/timetable.hpp>
#include <viper/sim/geo.hpp>
#include <viper/sim/units.hpp>
#include <viper/sim/vec.hpp>

#include <cmath>
#include <numbers>

namespace viper::mission {

namespace {

constexpr double kDay = 86'400.0;    // s
constexpr double kHour = 3'600.0;    // s
constexpr double kMile = 1'852.0;    // m
constexpr double kRadius = 6.371e6;  // m, near enough to turn a chord into an arc

double seconds_for(const Leg& leg) {
    return leg.way.distance_nm / leg.speed_kt * kHour;
}

// Chooses the speeds of a span and tells how well they fit. `begin`: arrival at its first leg.
Span plan_span(const Route& route, std::vector<Leg>& legs, Span span, double begin) {
    double own_s = 0.0;
    double open_nm = 0.0;
    for (std::size_t i = span.first; i <= span.last; ++i) {
        if (route[i + 1].speed_kt) {
            own_s += seconds_for(legs[i]);
        } else {
            open_nm += legs[i].way.distance_nm;
        }
    }
    span.shared = open_nm > 0.0;
    const double left_s = span.wanted_s - begin - own_s;
    const bool fits = span.shared && left_s > 0.0;
    const double speed = fits ? open_nm / left_s * kHour : kUsualSpeed;
    double arrival = begin;
    for (std::size_t i = span.first; i <= span.last; ++i) {
        if (!route[i + 1].speed_kt) {
            legs[i].speed_kt = speed;
        }
        arrival += seconds_for(legs[i]);
    }
    span.late_s = fits ? 0.0 : arrival - span.wanted_s;
    return span;
}

}  // namespace

Way way_between(const Steerpoint& from, const Steerpoint& to) noexcept {
    const auto on_ellipsoid = [](const Steerpoint& s) {
        return sim::geo::to_ecef(
            {sim::degrees(s.lat_deg), sim::degrees(s.lon_deg), sim::metres(0.0)});
    };
    const sim::Vec3 chord = on_ellipsoid(to) - on_ellipsoid(from);
    const sim::geo::NedFrame frame =
        sim::geo::ned_frame(sim::degrees(from.lat_deg), sim::degrees(from.lon_deg));
    const double course =
        core::dm::atan2(sim::dot(chord, frame.east), sim::dot(chord, frame.north)) * 180.0 /
        std::numbers::pi;
    const double arc = 2.0 * kRadius * core::dm::asin(sim::norm(chord) / (2.0 * kRadius));
    return {course < 0.0 ? course + 360.0 : course, arc / kMile};
}

Timetable timetable(const Route& route, double begin_s) {
    Timetable table;
    double arrival = 0.0;
    std::size_t planned = 0;  // legs that have their final speed and time
    const auto arrive = [&](std::size_t end) {
        for (; planned < end; ++planned) {
            arrival += seconds_for(table.legs[planned]);
            table.legs[planned].arrival_s = arrival;
        }
    };
    for (std::size_t i = 0; i + 1 < route.size(); ++i) {
        table.legs.push_back({way_between(route[i], route[i + 1]),
                              route[i + 1].speed_kt.value_or(kUsualSpeed), 0.0});
        if (const std::optional<int>& time = route[i + 1].time_s; time) {
            const Span span{
                .first = planned, .last = i, .wanted_s = std::remainder(*time - begin_s, kDay)};
            table.spans.push_back(plan_span(route, table.legs, span, arrival));
            arrive(i + 1);
        }
    }
    arrive(table.legs.size());
    return table;
}

Route with_speeds(Route route, double begin_s) {
    const Timetable table = timetable(route, begin_s);
    for (std::size_t i = 0; i < table.legs.size(); ++i) {
        route[i + 1].speed_kt = table.legs[i].speed_kt;
    }
    return route;
}

}  // namespace viper::mission
