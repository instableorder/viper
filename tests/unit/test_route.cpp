// Routes: their file, and the way and the time from steerpoint to steerpoint.
#include "test_harness.hpp"

#include <viper/mission/route.hpp>
#include <viper/mission/timetable.hpp>

#include <cmath>
#include <cstddef>
#include <format>
#include <string>
#include <string_view>
#include <vector>

namespace mission = viper::mission;
using mission::Route;
using mission::Steerpoint;
using mission::Timetable;

namespace {

constexpr double kBegin = 18.5 * 3600.0;  // 18:30:00

bool near(double a, double b, double tolerance) {
    return std::abs(a - b) <= tolerance;
}

std::vector<mission::RouteError> errors_of(std::string_view text) {
    mission::Plan plan;
    std::vector<mission::RouteError> errors;
    CHECK(mission::parse_plan(text, plan, errors) == errors.empty());
    return errors;
}

int at(int hours, int minutes, int seconds = 0) {
    return (hours * 60 + minutes) * 60 + seconds;
}

// Due east along 36 N, so many legs of about 24 nautical miles.
Route eastward(int legs) {
    Route route;
    for (int i = 0; i <= legs; ++i) {
        Steerpoint s;
        s.lat_deg = 36.0;
        s.lon_deg = -116.0 + 0.5 * i;
        s.altitude_ft = 20'000.0;
        route.push_back(s);
    }
    return route;
}

}  // namespace

VIPER_TEST("route: a file goes there and back") {
    constexpr std::string_view kText =
        "# Viper route, format 1\r\n"
        "steerpoint 36.2274 -115.046 alt=1870 name=NELLIS\r\n"
        "\n"
        "steerpoint 36.5 -114.9 alt=12000 speed=350 name=\"First turn\"  # climb\n"
        "steerpoint 37.22 -116.7 alt=16000 kind=initial\n"
        "steerpoint 36.97 -116.6 alt=14000 time=18:50 kind=target name=TARGET";
    mission::Plan plan;
    std::vector<mission::RouteError> errors;
    CHECK(mission::parse_plan(kText, plan, errors));
    const Route& route = plan.route;
    CHECK(route.size() == 4);
    CHECK(route[1].name == "First turn");
    CHECK(route[1].speed_kt == 350.0);
    CHECK(route[2].kind == Steerpoint::Kind::Initial);
    CHECK(route[3].time_s == at(18, 50));
    CHECK(plan.flight == mission::Flight{});
    mission::Plan again;
    CHECK(mission::parse_plan(mission::format_plan(plan), again, errors));
    CHECK(again == plan);

    const std::string with_flight =
        "flight takeoff=06:15 wind=310/20.5 stores=-,kestrel,-,-,-,-,-,kestrel,-\n" +
        std::string{kText};
    CHECK(mission::parse_plan(with_flight, plan, errors));
    CHECK(plan.flight.takeoff_s == at(6, 15));
    CHECK((plan.flight.wind == mission::Wind{310.0, 20.5}));
    CHECK(plan.flight.stores == "-,kestrel,-,-,-,-,-,kestrel,-");
    CHECK(mission::parse_plan(mission::format_plan(plan), again, errors));
    CHECK(again == plan);
    CHECK(mission::parse_plan("flight wind=calm", plan, errors));
    CHECK(plan.flight.wind == mission::Wind{} && !plan.flight.takeoff_s && !plan.flight.stores);
}

VIPER_TEST("route: a mistake is reported with its line, the rest is read") {
    constexpr std::string_view kFirst = "steerpoint 36 -115 alt=0\n";
    for (const std::string_view bad :
         {"waypoint 36 -115 alt=1000", "steerpoint 36 alt=1000", "steerpoint 91 -115 alt=1000",
          "steerpoint 36 -115", "steerpoint 36 -115 alt=60000",
          "steerpoint 36 -115 alt=1000 speed=0", "steerpoint 36 -115 alt=1000 time=24:00",
          "steerpoint 36 -115 alt=1000 time=1850",
          "steerpoint 36 -115 alt=1000 time=18:50 speed=400", "steerpoint 36 -115 alt=1000 kind=ip",
          "steerpoint 36 -115 alt=1000 mach=2", "steerpoint 36 -115 alt=1000 name=\"x",
          "flight takeoff=630", "flight wind=310", "flight wind=400/10", "flight wind=310/400",
          "flight fuel=1"}) {
        const std::vector<mission::RouteError> errors =
            errors_of(std::format("{}{}\n{}", kFirst, bad, "steerpoint 37 -115 alt=1000"));
        CHECK(errors.size() == 1);
        CHECK(!errors.empty() && errors[0].line == 2 && !errors[0].message.empty());
    }
    CHECK(errors_of("steerpoint 36 -115 alt=0 time=18:30").size() == 1);
    std::string many;
    for (std::size_t i = 0; i < mission::kMostSteerpoints; ++i) {
        many += kFirst;
    }
    CHECK(errors_of(many).empty());
    CHECK(errors_of(many + std::string{kFirst}).size() == 1);
}

VIPER_TEST("route: courses and distances on the ellipsoid") {
    const auto way = [](double lat0, double lon0, double lat1, double lon1) {
        Steerpoint a;
        a.lat_deg = lat0;
        a.lon_deg = lon0;
        Steerpoint b;
        b.lat_deg = lat1;
        b.lon_deg = lon1;
        return mission::way_between(a, b);
    };
    // A degree of latitude from 36 N is 110 968 m, one of longitude there 90 164 m (WGS-84).
    const mission::Way north = way(36.0, -115.0, 37.0, -115.0);
    CHECK(near(north.distance_nm, 110'968.0 / 1852.0, 0.02));
    CHECK(near(north.course_deg, 0.0, 1e-6));
    const mission::Way west = way(36.0, -115.0, 36.0, -116.0);
    CHECK(near(west.distance_nm, 90'164.0 / 1852.0, 0.02));
    CHECK(near(west.course_deg, 270.3, 0.05));  // the straight way bulges to the north
    CHECK(near(way(37.0, -115.0, 36.0, -115.0).course_deg, 180.0, 1e-6));
    CHECK(way(36.0, -115.0, 36.0, -115.0).distance_nm == 0.0);
}

VIPER_TEST("route: legs without speeds share one that meets a time") {
    Route route = eastward(5);
    route[1].speed_kt = 300.0;
    route[3].time_s = at(18, 42);
    const Timetable table = mission::timetable(route, kBegin);
    CHECK(table.legs.size() == 5);
    CHECK(table.legs[0].speed_kt == 300.0);
    CHECK(near(table.legs[1].speed_kt, table.legs[2].speed_kt, 1e-9));
    CHECK(near(table.legs[2].arrival_s, 720.0, 1e-6));
    CHECK(table.legs[3].speed_kt == mission::kUsualSpeed);
    CHECK(table.spans.size() == 1);
    CHECK(table.spans[0].shared);
    CHECK(table.spans[0].late_s == 0.0);

    // A second time begins where the first one ends.
    route[5].time_s = at(18, 50);
    const Timetable two = mission::timetable(route, kBegin);
    CHECK(near(two.legs[2].arrival_s, 720.0, 1e-6));
    CHECK(near(two.legs[4].arrival_s, 1200.0, 1e-6));
    CHECK(two.spans.size() == 2);
    CHECK(two.spans[1].first == 3);
}

VIPER_TEST("route: a time that no speed can meet is missed by so much") {
    // Every leg has a speed of its own: about 24.3 miles at 486 knots take 3 minutes.
    Route route = eastward(2);
    route[1].speed_kt = 486.0;
    route[2].speed_kt = 486.0;
    route[2].time_s.reset();
    route.push_back(route.back());
    route[3].speed_kt.reset();
    route[3].time_s = at(18, 35);  // no way is left to make it good
    const Timetable late = mission::timetable(route, kBegin);
    CHECK(!late.spans[0].shared);
    CHECK(near(late.spans[0].late_s, 60.0, 2.0));
    route[3].time_s = at(18, 40);
    CHECK(near(mission::timetable(route, kBegin).spans[0].late_s, -240.0, 2.0));

    // Before the beginning, and past midnight.
    Route early = eastward(1);
    early[1].time_s = at(18, 0);
    const Timetable before = mission::timetable(early, kBegin);
    CHECK(before.spans[0].shared);
    CHECK(before.spans[0].late_s > 1800.0);
    CHECK(before.legs[0].speed_kt == mission::kUsualSpeed);
    early[1].time_s = at(0, 5);
    CHECK(near(mission::timetable(early, at(23, 55)).legs[0].arrival_s, 600.0, 1e-6));
    CHECK(mission::with_speeds({}, kBegin).empty());
    CHECK(mission::timetable({}, kBegin).legs.empty());
}
