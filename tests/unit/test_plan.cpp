// The plan of a flight: what one can change, and take back.
#include "test_harness.hpp"

#include <viper/core/pcg.hpp>
#include <viper/mission/plan.hpp>
#include <viper/mission/route.hpp>

#include <array>
#include <cstddef>
#include <cstdint>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace mission = viper::mission;
using mission::Plan;
using mission::PlanEditor;
using Kind = mission::Steerpoint::Kind;

namespace {

Plan at_nellis() {
    mission::Steerpoint s;
    s.lat_deg = 36.2274;
    s.lon_deg = -115.046;
    s.altitude_ft = 1870.0;
    s.name = "NELLIS";
    return {{s}, {}};
}

}  // namespace

VIPER_TEST("plan: steerpoints come after the selected one, and go") {
    PlanEditor e{at_nellis()};
    CHECK(e.insert({36.5, -115.0}));
    CHECK(e.insert({37.0, -115.5}));
    CHECK(e.selected() == 2);
    CHECK(e.steerpoint().altitude_ft == 20'000.0);  // one climbs after the take-off
    CHECK(e.change("alt", "14000").empty());
    e.select(1);
    CHECK(e.insert({36.7, -115.123456}));
    CHECK(e.selected() == 2);
    CHECK(e.steerpoint().lon_deg == -115.1235);
    CHECK(e.steerpoint().altitude_ft == 20'000.0);
    e.select(99);
    CHECK(e.selected() == 3);
    CHECK(e.insert({37.0, -116.0}));
    CHECK(e.steerpoint().altitude_ft == 14'000.0);  // as the one before

    CHECK(e.insert_landing());
    CHECK(e.selected() == 5);
    CHECK(e.steerpoint().name == "NELLIS" && e.steerpoint().speed_kt == 160.0);
    CHECK(e.steerpoint().lat_deg == 36.2274);

    CHECK(e.remove() && e.selected() == 4 && e.plan().route.size() == 5);
    e.select(0);
    CHECK(!e.remove());
    CHECK(!e.move(0, {37.0, -115.0}));
    CHECK(!e.change("alt", "5000").empty());
    CHECK(e.change("name", "HOME").empty());
    while (e.plan().route.size() < mission::kMostSteerpoints) {
        CHECK(e.insert({36.5, -115.0}));
    }
    CHECK(!e.insert({36.5, -115.0}));
    CHECK(!e.insert_landing());
}

VIPER_TEST("plan: a speed takes the place of a time, and without a value both go") {
    PlanEditor e{at_nellis()};
    CHECK(e.insert({37.0, -115.5}));
    CHECK(e.change("time", "18:50").empty());
    CHECK(e.steerpoint().time_s == (18 * 60 + 50) * 60);
    CHECK(e.change("speed", "480").empty());
    CHECK(e.steerpoint().speed_kt == 480.0 && !e.steerpoint().time_s);
    const std::uint64_t before = e.revision();
    for (const auto& [key, value] :
         {std::pair{"alt", "high"}, std::pair{"alt", ""}, std::pair{"alt", "90000"},
          std::pair{"time", "25:00"}, std::pair{"speed", "-5"}, std::pair{"kind", "lunch"},
          std::pair{"colour", "red"}}) {
        CHECK(!e.change(key, value).empty());
    }
    CHECK(e.change("speed", "480").empty());  // as it is
    CHECK(e.revision() == before);
    CHECK(e.change("speed", "").empty());
    CHECK(!e.steerpoint().speed_kt && !e.steerpoint().time_s);
    CHECK(e.change("kind", "target").empty() && e.steerpoint().kind == Kind::Target);
    CHECK(e.change("name", "a \"b\" #c").empty() && e.steerpoint().name == "a b #c");
}

VIPER_TEST("plan: every change can be taken back, a drag as one") {
    PlanEditor e{at_nellis()};
    CHECK(!e.can_undo() && !e.undo() && !e.redo());
    CHECK(e.insert({36.5, -115.0}));
    const Plan placed = e.plan();
    for (int i = 1; i <= 20; ++i) {
        CHECK(e.move(1, {36.5 + 0.01 * i, -115.0}));
    }
    e.drop();
    const Plan dragged = e.plan();
    CHECK(e.move(1, {37.0, -115.0}));
    e.drop();
    CHECK(e.undo() && e.plan() == dragged);
    CHECK(e.undo() && e.plan() == placed && e.selected() == 1);
    CHECK(e.undo() && e.plan() == at_nellis() && e.selected() == 0);
    CHECK(!e.undo());
    CHECK(e.redo() && e.redo() && e.plan() == dragged);
    CHECK(e.change("alt", "9000").empty());
    CHECK(!e.can_redo());  // another way was taken
    e.replace(at_nellis());
    CHECK(e.plan() == at_nellis());
    CHECK(e.undo() && e.plan().route.size() == 2);
}

VIPER_TEST("plan: whatever one does, the file can hold it, and undo leads back") {
    constexpr std::array<std::string_view, 5> kKeys{"alt", "speed", "time", "kind", "name"};
    constexpr std::array<std::string_view, 9> kValues{
        "", "450", "18:50", "18:50:30", "target", "turn", "first go", "#1", "a=b \"c\""};
    constexpr std::array<std::string_view, 4> kFlightKeys{"takeoff", "wind", "stores", "date"};
    constexpr std::array<std::string_view, 6> kFlightValues{"",         "06:30", "310/20",
                                                            "5.5/7.25", "calm",  "-,x y,\""};
    viper::core::Pcg32 random{20270101, 1};
    const auto any = [&random](std::size_t below) {
        return static_cast<std::size_t>(random.next_below(static_cast<std::uint32_t>(below)));
    };
    for (int round = 0; round < 50; ++round) {
        PlanEditor e{at_nellis()};
        std::vector<Plan> seen{e.plan()};
        for (int i = 0; i < 150; ++i) {
            const mission::Place at{36.0 + 0.0001 * static_cast<double>(any(20'000)), -116.0};
            switch (any(7)) {
                case 0:
                case 1: (void)e.insert(at); break;
                case 2: (void)e.remove(); break;
                case 3: (void)e.insert_landing(); break;
                case 4:
                    (void)e.move(any(26), at);
                    e.drop();
                    break;
                case 5:
                    (void)e.change_flight(kFlightKeys[any(kFlightKeys.size())],
                                          kFlightValues[any(kFlightValues.size())]);
                    break;
                default: (void)e.change(kKeys[any(kKeys.size())], kValues[any(kValues.size())]);
            }
            if (e.plan() != seen.back()) {
                seen.push_back(e.plan());
            }
            e.select(any(26));
        }
        Plan read;
        std::vector<mission::RouteError> errors;
        CHECK(mission::parse_plan(mission::format_plan(e.plan()), read, errors));
        CHECK(read == e.plan());
        CHECK(read.route.size() <= mission::kMostSteerpoints);
        for (auto plan = seen.rbegin(); plan != seen.rend(); ++plan) {
            while (e.plan() != *plan && e.undo()) {
            }
            CHECK(e.plan() == *plan);
        }
    }
}

VIPER_TEST("plan: a steerpoint between two others leaves the way as it was") {
    PlanEditor e{at_nellis()};
    CHECK(!e.insert_between(0, {36.5, -115.0}));  // there is no next one
    CHECK(e.insert({36.8274, -115.046}));
    CHECK(e.change("alt", "13870").empty() && e.change("speed", "450").empty());
    CHECK(e.insert({37.0, -116.0}));
    CHECK(e.insert_between(0, {36.5274, -115.046}));
    CHECK(e.selected() == 1 && e.plan().route.size() == 4);
    CHECK(e.steerpoint().altitude_ft == 7'900.0);  // halfway up
    CHECK(e.steerpoint().speed_kt == 450.0);
    const Plan placed = e.plan();
    // Pulled out of the line in one go: one change.
    CHECK(e.undo() && e.plan().route.size() == 3);
    CHECK(e.insert_between(0, {36.5274, -115.046}));
    CHECK(e.plan() == placed);
    CHECK(e.move(1, {36.6, -115.5}) && e.move(1, {36.6, -115.6}));
    e.drop();
    CHECK(e.undo() && e.plan().route.size() == 3);
    // After a click it is another one.
    CHECK(e.insert_between(0, {36.5274, -115.046}));
    e.drop();
    CHECK(e.move(1, {36.6, -115.5}));
    CHECK(e.undo() && e.plan() == placed);
}
