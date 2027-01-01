// The mission planner as it is used: the mouse on the map, typing in the table, and the flight
// that comes out of it.
#include "departures.hpp"
#include "menu_rig.hpp"
#include "plan_check.hpp"
#include "planner.hpp"
#include "test_harness.hpp"

#include <viper/fight/flight_world.hpp>
#include <viper/flight/flight.hpp>
#include <viper/flight/route_check.hpp>
#include <viper/mission/plan.hpp>
#include <viper/mission/route.hpp>
#include <viper/mission/timetable.hpp>
#include <viper/sim/world.hpp>
#include <viper/ui/map_element.hpp>

#include <RmlUi/Core.h>
#include <RmlUi/Core/Elements/ElementFormControlInput.h>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <optional>
#include <string>

using namespace viper::menutest;
namespace app = viper::app;
namespace fight = viper::fight;
namespace flight = viper::flight;
namespace fm = viper::fm;
namespace map = viper::map;
namespace mission = viper::mission;
namespace sim = viper::sim;
using Kind = mission::Steerpoint::Kind;

namespace {

constexpr auto kTab = Rml::Input::KI_TAB;
constexpr auto kInsert = Rml::Input::KI_INSERT;
constexpr auto kDelete = Rml::Input::KI_DELETE;

mission::Route example() {
    std::string error;
    return mission::load_plan(std::filesystem::path{VIPER_DATA_DIR} / "routes" / "ranges.route",
                              error)
        .value_or(mission::Plan{})
        .route;
}

fight::Start with_route(mission::Route route) {
    fight::Start start;
    start.route = std::move(route);
    return start;
}

// The planner, opened.
struct Desk : Rig {
    explicit Desk(const Window& window = kUsual, const fight::Start& common = {},
                  const std::filesystem::path& plans = {})
        : Rig(window, common, plans) {
        menu.show_planner();
        settle();
    }

    void settle() {
        for (int i = 0; i < 3; ++i) {
            frame();
        }
    }

    [[nodiscard]] const mission::Route& route() { return menu.planner()->plan().route; }
    [[nodiscard]] viper::ui::MapElement& the_map() const {
        return dynamic_cast<viper::ui::MapElement&>(*find("map").at(0));
    }
    // Of the window, at so much of the map's width and height.
    [[nodiscard]] Rml::Vector2f on_map(float across, float down) const {
        const Rml::Vector2f size = the_map().GetBox().GetSize();
        return the_map().GetAbsoluteOffset(Rml::BoxArea::Content) +
               Rml::Vector2f{size.x * across, size.y * down};
    }
    [[nodiscard]] Rml::Vector2f pixel_of(const mission::Steerpoint& s) const {
        const map::Point p = the_map().view().pixel({s.lat_deg, s.lon_deg});
        return the_map().GetAbsoluteOffset(Rml::BoxArea::Content) +
               Rml::Vector2f{static_cast<float>(p.x), static_cast<float>(p.y)};
    }
    void drag(Rml::Vector2f from, Rml::Vector2f to) {
        Rml::Context& c = *ui.context;
        (void)c.ProcessMouseMove(static_cast<int>(from.x), static_cast<int>(from.y), 0);
        (void)c.ProcessMouseButtonDown(0, 0);
        constexpr int kSteps = 8;
        for (int i = 1; i <= kSteps; ++i) {
            const Rml::Vector2f at = from + (to - from) * (static_cast<float>(i) / kSteps);
            (void)c.ProcessMouseMove(static_cast<int>(at.x), static_cast<int>(at.y), 0);
            frame();
        }
        (void)c.ProcessMouseButtonUp(0, 0);
        settle();
    }
    void write(const char* text) {
        (void)ui.context->ProcessTextInput(Rml::String{text});
        frame();
    }
    void ctrl(Rml::Input::KeyIdentifier key) {
        (void)ui.context->ProcessKeyDown(key, Rml::Input::KM_CTRL);
        (void)ui.context->ProcessKeyUp(key, Rml::Input::KM_CTRL);
        settle();
    }
    void right_click(Rml::Vector2f at) {
        (void)ui.context->ProcessMouseMove(static_cast<int>(at.x), static_cast<int>(at.y), 0);
        (void)ui.context->ProcessMouseButtonDown(1, 0);
        (void)ui.context->ProcessMouseButtonUp(1, 0);
        settle();
    }
    // The line of the menu that says this.
    void choose(const std::string& text) {
        const Rml::ElementList items = find("#actions item .text");
        for (std::size_t i = 0; i < items.size(); ++i) {
            if (items[i]->GetInnerRML() == text) {
                click(middle_of("#actions item .text", i));
                settle();
                return;
            }
        }
        std::fprintf(stderr, "no '%s' in the menu\n", text.c_str());
        CHECK(items.empty() && text.empty());
    }
    // The place of the field is that of this value.
    [[nodiscard]] bool field_is_over(const char* cell, std::size_t line) const {
        const Rml::ElementList fields = find("#field");
        if (fields.size() != 1) {
            return false;
        }
        const Rml::Vector2f middle = middle_of("#field", 0) - middle_of(cell, line);
        return std::abs(middle.x) < 2.0F && std::abs(middle.y) < 2.0F;
    }
};

}  // namespace

VIPER_TEST("planner: a click on the map adds a steerpoint, which can be dragged") {
    Desk desk;
    CHECK(desk.route().size() == 1);
    CHECK(desk.route()[0].name == "NELLIS");
    const Rml::Vector2f first = desk.on_map(0.4F, 0.3F);
    desk.click(first);
    desk.settle();
    CHECK(desk.route().size() == 2);
    CHECK((desk.pixel_of(desk.route()[1]) - first).Magnitude() < 3.0F);
    CHECK(desk.find("stpt").size() == 2);
    desk.click(desk.on_map(0.6F, 0.4F));
    desk.settle();
    CHECK(desk.route().size() == 3);

    // On a steerpoint it selects that one; the next one comes after it.
    desk.click(desk.pixel_of(desk.route()[1]));
    desk.settle();
    CHECK(desk.route().size() == 3);
    CHECK(desk.text_of("stpt.on .number") == "2");
    const mission::Steerpoint last = desk.route()[2];
    const Rml::Vector2f there = desk.on_map(0.45F, 0.6F);
    desk.drag(desk.pixel_of(desk.route()[1]), there);
    CHECK(desk.route().size() == 3);
    CHECK((desk.pixel_of(desk.route()[1]) - there).Magnitude() < 3.0F);
    desk.ctrl(Rml::Input::KI_Z);  // the whole drag
    CHECK((desk.pixel_of(desk.route()[1]) - first).Magnitude() < 3.0F);
    desk.click(desk.on_map(0.5F, 0.7F));
    desk.settle();
    CHECK(desk.route().size() == 4);
    CHECK(desk.route()[3] == last);

    // Dragging the ground moves the map and adds nothing. A hand that slips a little still clicks.
    desk.ui.context->ProcessMouseWheel(-3.0F, 0);
    desk.settle();
    const Rml::Vector2f before = desk.pixel_of(last);
    desk.drag(desk.on_map(0.9F, 0.9F), desk.on_map(0.85F, 0.85F));
    CHECK((desk.pixel_of(last) - before).Magnitude() > 20.0F);
    CHECK(desk.route().size() == 4);
    desk.drag(desk.on_map(0.9F, 0.9F), desk.on_map(0.9F, 0.9F) + Rml::Vector2f{2.0F, 1.0F});
    CHECK(desk.route().size() == 5);
}

VIPER_TEST("planner: one types over the values of the table") {
    for (const Window& window : {kUsual, kSmall}) {
        Desk desk{window, with_route(example())};
        desk.click(desk.middle_of("stpt .alt", 4));
        CHECK(desk.menu.typing());
        CHECK(desk.field_is_over("stpt .alt", 4));
        desk.write("26,500");  // over what was there
        (void)desk.press({kEnter});
        CHECK(!desk.menu.typing());
        CHECK(desk.route()[4].altitude_ft == 26'500.0);
        CHECK(desk.find("stpt .alt")[4]->GetInnerRML() == "26,500");

        // Tab leads on, Esc leaves it as it was.
        desk.settle();
        (void)desk.press({kEnter});
        desk.settle();
        (void)desk.press({kTab});
        CHECK(desk.field_is_over("stpt .speed", 4));
        desk.write("480");
        (void)desk.press({kTab});
        CHECK(desk.route()[4].speed_kt == 480.0);
        CHECK(desk.field_is_over("stpt .time", 4));
        desk.write("1841");
        CHECK(desk.press({kEsc}) == Choice::None);
        CHECK(!desk.menu.typing());
        CHECK(desk.route()[4].speed_kt == 480.0 && !desk.route()[4].time_s);

        // Down the column, and what is wrong stays there to be mended.
        desk.click(desk.middle_of("stpt .time", 4));
        desk.write("1841");
        (void)desk.press({kDown});
        CHECK(desk.route()[4].time_s == (18 * 60 + 41) * 60);
        CHECK(desk.field_is_over("stpt .time", 5));
        desk.write("25:00");
        (void)desk.press({kEnter});
        CHECK(desk.menu.typing());
        CHECK(desk.find("#field.wrong").size() == 1);
        CHECK(desk.find(".message").size() == 1);
        desk.write("x");
        // A click elsewhere ends it; what was wrong is as it was.
        desk.click(desk.middle_of("stpt .number", 6));
        CHECK(!desk.menu.typing());
        CHECK(!desk.route()[5].time_s);

        // Without a value it is worked out again.
        desk.click(desk.middle_of("stpt .time", 4));
        (void)desk.press({Rml::Input::KI_BACK, kEnter});
        CHECK(!desk.route()[4].time_s);
        desk.click(desk.middle_of("stpt .who", 6));
        desk.write("go west");
        (void)desk.press({kEnter});
        CHECK(desk.route()[6].name == "GO WEST");
        // The first one only has a name.
        desk.click(desk.middle_of("stpt .alt", 0));
        CHECK(!desk.menu.typing());
    }
}

VIPER_TEST("planner: what one typed counts when one goes on at the map") {
    Desk desk{kUsual};
    desk.click(desk.on_map(0.4F, 0.3F));
    desk.settle();
    desk.click(desk.middle_of("stpt .alt", 1));
    desk.write("15000");
    desk.click(desk.on_map(0.6F, 0.6F));
    desk.settle();
    CHECK(desk.route().size() == 3);
    CHECK(desk.route()[1].altitude_ft == 15'000.0);
    CHECK(desk.route()[2].altitude_ft == 15'000.0);
}

VIPER_TEST("planner: keys alone make a route and fly it") {
    for (const Window& window : {kUsual, kSmall}) {
        Desk desk{window};
        CHECK(desk.press({kInsert}) == Choice::None);
        desk.settle();
        (void)desk.press({kInsert});
        desk.settle();
        CHECK(desk.route().size() == 3);
        (void)desk.press({kUp});
        desk.settle();
        CHECK(desk.text_of("stpt.on .number") == "2");
        (void)desk.press({kDelete});
        desk.settle();
        CHECK(desk.route().size() == 2);
        desk.ctrl(Rml::Input::KI_Z);
        CHECK(desk.route().size() == 3);
        desk.ctrl(Rml::Input::KI_Y);
        CHECK(desk.route().size() == 2);
        (void)desk.press({kDown});
        desk.settle();
        CHECK(desk.press({kRight, kEnter}) == Choice::FlyPlan);
        CHECK(desk.press({kLeft, kEsc}) == Choice::Back);
        CHECK(desk.route().size() == 2);
    }
}

VIPER_TEST("planner: with as many steerpoints as there can be, each line can be reached") {
    Desk desk{kSmall};
    for (std::size_t i = 1; i < mission::kMostSteerpoints + 2; ++i) {
        (void)desk.press({kInsert});
        desk.settle();
    }
    CHECK(desk.route().size() == mission::kMostSteerpoints);
    CHECK(desk.find(".message").size() == 1);
    Rml::Element* const lines = desk.find("#lines").at(0);
    const auto in_sight = [&](std::size_t i) {
        const float y = desk.middle_of("stpt", i).y - lines->GetAbsoluteOffset().y;
        return y > 0.0F && y < lines->GetBox().GetSize().y;
    };
    CHECK(in_sight(24) && !in_sight(0));
    (void)desk.press({kEnter});
    desk.settle();
    CHECK(desk.field_is_over("stpt .alt", 24));
    (void)desk.press({kEsc});
    desk.settle();
    for (int i = 0; i < 24; ++i) {
        (void)desk.press({kUp});
        desk.settle();
    }
    CHECK(in_sight(0) && !in_sight(24));
}

VIPER_TEST("planner: a click on the sign makes it an initial point or a target") {
    Desk desk{kUsual, with_route(example())};
    const Rml::Vector2f sign = desk.middle_of("stpt .sign", 2);
    for (const Kind kind : {Kind::Initial, Kind::Target, Kind::Turn}) {
        desk.click(sign);
        desk.settle();
        CHECK(desk.route()[2].kind == kind);
    }
    desk.click(desk.middle_of(".keys key", 2));  // Land
    desk.settle();
    CHECK(desk.route().size() == 15);
    CHECK(desk.route()[14].lat_deg == desk.route()[0].lat_deg);
}

VIPER_TEST("planner: a time that cannot be met is marked, with the earliest that can") {
    Desk desk{kUsual, with_route(example())};
    desk.menu.planner()->wait_for_check();
    desk.settle();
    CHECK(desk.find(".speed.bad").empty());
    CHECK(desk.find(".remarks.bad").empty());
    desk.click(desk.middle_of("stpt .time", 8));
    desk.write("18:41");
    (void)desk.press({kEnter});
    desk.menu.planner()->wait_for_check();
    desk.settle();
    CHECK(desk.find(".speed.bad").size() == 7);
    CHECK(desk.find(".remarks.bad p").size() == 2);
    desk.click(desk.middle_of(".keys key", 3));  // Undo
    desk.menu.planner()->wait_for_check();
    desk.settle();
    CHECK(desk.find(".speed.bad").empty());
}

VIPER_TEST(
    "planner: the plan is still there after the screens were read again, and after a visit") {
    Desk desk{kUsual, with_route(example())};
    (void)desk.press({kInsert});
    desk.settle();
    desk.menu.reload();
    desk.settle();
    CHECK(desk.find("stpt").size() == 15);
    desk.menu.go_back();
    CHECK(desk.menu.screen() == Screen::Main);
    desk.menu.show_planner("no such <file>");
    desk.settle();
    CHECK(desk.text_of(".message") == "No start: no such &lt;file&gt;");
    CHECK(desk.find("stpt").size() == 15);
    desk.click(desk.on_map(0.3F, 0.3F));
    desk.settle();
    CHECK(desk.find(".message").empty());
}

VIPER_TEST("planner: the newest plan is the one that is checked") {
    app::PlanCheck check{VIPER_DATA_DIR, kTheatre};
    CHECK(!check.take());
    for (std::uint64_t i = 1; i <= 20; ++i) {
        check.ask({i, example(), {}});
    }
    check.wait();
    const auto answer = check.take();
    CHECK(answer && answer->number == 20 && answer->check.needs.size() == 13);
    CHECK(!check.take());
    check.ask({21, example(), {}});  // and goes while it is busy
}

VIPER_TEST("planner: a planned flight begins where and when the plan says") {
    const std::filesystem::path data{VIPER_DATA_DIR};
    fight::Start common = with_route({});
    common.bandit = fight::Setup{};
    const mission::Plan plan{example(), {}};
    const auto begin = [&](const std::optional<std::size_t>& at) {
        const app::Departure d = app::planned_flight(common, plan, at, nullptr);
        sim::World world{1};
        fight::FlightWorld flying{world, data, nullptr};
        CHECK(flying.session.load_snapshot(world, fight::start_state(d.start, data, nullptr)).ok);
        const auto to = flying.fight.destination(world);
        CHECK(to.has_value());
        return std::pair{flying.session.flight.view(world), to ? to->number : 0};
    };
    constexpr double kDegrees = 57.29577951308232;
    const auto [parked, second] = begin(std::nullopt);
    CHECK(parked.data.weight_on_wheels && second == 2);

    const mission::Timetable table = mission::timetable(plan.route, 18.5 * 3600.0);
    const app::Departure late = app::planned_flight(common, plan, 7, nullptr);
    CHECK(std::abs(late.start.flown_s - table.legs[6].arrival_s) < 0.1);
    for (const std::size_t at : {std::size_t{1}, std::size_t{7}, std::size_t{13}}) {
        const auto [jet, next] = begin(at);
        const mission::Steerpoint& s = plan.route[at];
        CHECK(!jet.data.weight_on_wheels);
        CHECK(std::abs(jet.data.latitude * kDegrees - s.lat_deg) < 1e-6);
        CHECK(std::abs(jet.data.longitude * kDegrees - s.lon_deg) < 1e-6);
        constexpr double kSeaLevel = 99.0;  // feet: only terrain knows it exactly
        CHECK(std::abs(jet.data.altitude / 0.3048 - s.altitude_ft) < kSeaLevel);
        CHECK(next == (at == 13 ? 14 : static_cast<int>(at) + 2));
        CHECK(std::abs((jet.sim_days - parked.sim_days) * 86'400.0 - table.legs[at - 1].arrival_s) <
              0.1);
        if (at < 13) {
            CHECK(std::abs(std::remainder(
                      jet.data.heading * kDegrees - table.legs[at].way.course_deg, 360.0)) < 0.1);
        }
    }
    // The first steerpoint is the runway's, and so is one that there is not.
    CHECK(begin(0).second == 2);
    CHECK(begin(99).second == 2);
}

VIPER_TEST("planner: take-off time and wind are typed") {
    for (const Window& window : {kUsual, kSmall}) {
        Desk desk{window, with_route(example())};
        const auto plan = [&desk]() -> const mission::Plan& { return desk.menu.planner()->plan(); };
        desk.click(desk.middle_of("#takeoff", 0));
        desk.settle();
        CHECK(desk.field_is_over("#takeoff", 0));
        desk.write("1815");
        (void)desk.press({kTab});
        CHECK(plan().flight.takeoff_s == (18 * 60 + 15) * 60);
        CHECK(desk.find("stpt .time")[0]->GetInnerRML() == "18:15:00");
        CHECK(desk.field_is_over("#wind", 0));
        desk.write("31020");
        (void)desk.press({kEnter});
        desk.settle();
        CHECK((plan().flight.wind == mission::Wind{310.0, 20.0}));
        CHECK(desk.text_of("#wind") == "310/20");

        desk.click(desk.middle_of("#wind", 0));
        desk.settle();
        desk.write("north");
        (void)desk.press({kEnter});
        CHECK(desk.find("#field.wrong").size() == 1);
        (void)desk.press({kEsc});
        desk.settle();
        CHECK(desk.text_of("#wind") == "310/20");

        const app::Departure d = app::planned_flight({}, plan(), std::nullopt, nullptr);
        CHECK(d.start.spawn.wind_kt == 20.0);
        CHECK(d.line.time == "18:15");
    }
}

VIPER_TEST("planner: a plan is saved under a name, and loaded again as it was") {
    const std::filesystem::path plans =
        std::filesystem::temp_directory_path() / "viper_test_planner_plans";
    std::filesystem::remove_all(plans);
    {
        Desk desk{kSmall, with_route(example()), plans};
        // A copy: it changes.
        const auto plan = [&desk]() -> mission::Plan { return desk.menu.planner()->plan(); };
        const auto save_as = [&desk](const char* name) {
            desk.click(desk.middle_of(".top key", 1));
            desk.settle();
            CHECK(desk.field_is_over("#plan", 0));
            desk.write(name);
            (void)desk.press({kEnter});
            desk.settle();
        };
        CHECK(desk.text_of("#plan") == "Mission planner");
        desk.click(desk.middle_of("#wind", 0));
        desk.settle();
        desk.write("310/20");
        (void)desk.press({kEnter});
        desk.settle();
        save_as("../Red: \"Flag\" 1");
        CHECK(std::filesystem::exists(plans / "Red Flag 1.route"));
        CHECK(desk.text_of("#plan") == "Red Flag 1");
        const mission::Plan first = plan();
        (void)desk.press({kInsert});
        desk.settle();
        CHECK(desk.text_of("#plan") == "Red Flag 1 *");
        desk.menu.planner()->keep_as_last_flown();

        // Another name is another file. That of a plan that is there asks first.
        save_as("second");
        const mission::Plan second = plan();
        save_as("Red Flag 1");
        CHECK(desk.menu.typing());
        CHECK(desk.find(".message").size() == 1);
        std::string error;
        CHECK(mission::load_plan(plans / "Red Flag 1.route", error) == first);
        // To click elsewhere is no yes.
        desk.click(desk.middle_of("stpt .number", 1));
        desk.settle();
        CHECK(!desk.menu.typing());
        CHECK(mission::load_plan(plans / "Red Flag 1.route", error) == first);
        save_as("Red Flag 1");
        (void)desk.press({kEnter});
        desk.settle();
        CHECK(mission::load_plan(plans / "Red Flag 1.route", error) == second);

        desk.click(desk.middle_of(".top key", 0));
        desk.settle();
        const Rml::ElementList list = desk.find("#choices key");
        CHECK(list.size() == 4);
        CHECK(list.size() == 4 && list[0]->GetInnerRML() == "Last flown" &&
              list[3]->GetInnerRML() == "ranges (example)");
        desk.click(desk.middle_of("#choices key", 3));
        desk.settle();
        CHECK(plan().route == example());
        CHECK((plan().flight.wind == mission::Wind{310.0, 20.0}));  // the file does not say
        CHECK(desk.text_of("#plan") == "Mission planner");
        desk.ctrl(Rml::Input::KI_Z);  // loading can be taken back
        CHECK(plan() == second);
        std::ofstream{plans / "broken.route"} << "steerpoint\n";
        std::ofstream{plans / "odd.route"} << "flight stores=x\nsteerpoint 36 -115 alt=1\n";
        for (const std::size_t at : {std::size_t{2}, std::size_t{3}}) {
            desk.click(desk.middle_of(".top key", 0));
            desk.settle();
            desk.click(desk.middle_of("#choices key", at));
            desk.settle();
            CHECK(desk.find(".message").size() == 1);
            CHECK(plan() == second);
        }
    }
    {
        Desk desk{kUsual};  // without a folder
        CHECK(desk.find(".top key").size() == 1);
    }
    std::filesystem::remove_all(plans);
}

VIPER_TEST("planner: the strip shows the ground, and a leg that leads into it is marked") {
    // Around the small theatre the ground is close to sea level.
    Desk desk{kUsual, with_route(example())};
    desk.menu.planner()->wait_for_check();
    desk.settle();
    CHECK(desk.find("#strip mark.number.on").size() == 1);
    CHECK(desk.find("#strip mark.feet").size() >= 3);
    CHECK(desk.find("#strip mark.miles").size() >= 3);
    CHECK(desk.find(".alt.bad").empty());
    CHECK(desk.find(".remarks.bad").empty());
    for (const std::size_t at : {std::size_t{4}, std::size_t{5}}) {
        desk.click(desk.middle_of("stpt .alt", at));
        desk.write("-500");
        (void)desk.press({kEnter});
        desk.settle();
    }
    desk.menu.planner()->wait_for_check();
    desk.settle();
    CHECK(desk.find(".alt.bad").size() == 3);  // to 5, to 6, and from there
    CHECK(desk.find(".remarks.bad .warning").size() >= 3);
}

VIPER_TEST("planner: a click on a leg puts a steerpoint in between, a drag bends it") {
    Desk desk{kUsual};
    desk.click(desk.on_map(0.39F, 0.2F));
    desk.settle();
    desk.click(desk.on_map(0.63F, 0.2F));
    desk.settle();
    CHECK(desk.route().size() == 3);
    // The last one is selected. The click is a little beside the line, the steerpoint on it.
    const Rml::Vector2f between = desk.on_map(0.47F, 0.2F);
    desk.click(between + Rml::Vector2f{0.0F, 4.0F});
    desk.settle();
    CHECK(desk.route().size() == 4);
    CHECK((desk.pixel_of(desk.route()[2]) - between).Magnitude() < 2.5F);
    CHECK(desk.text_of("stpt.on .number") == "3");
    const mission::Route straight = desk.route();

    const Rml::Vector2f there = desk.on_map(0.55F, 0.5F);
    desk.drag(desk.on_map(0.55F, 0.2F), there);
    CHECK(desk.route().size() == 5);
    CHECK((desk.pixel_of(desk.route()[3]) - there).Magnitude() < 3.0F);
    CHECK(desk.route()[4] == straight[3] && desk.route()[2] == straight[2]);
    desk.ctrl(Rml::Input::KI_Z);  // all of it
    CHECK(desk.route() == straight);

    // With as many as there can be, the line stays and nothing else moves.
    desk.click(desk.middle_of("stpt .number", straight.size() - 1));
    desk.settle();
    while (desk.route().size() < mission::kMostSteerpoints) {
        (void)desk.press({kInsert});
        desk.settle();
    }
    const mission::Route full = desk.route();
    desk.drag(desk.on_map(0.59F, 0.2F), desk.on_map(0.59F, 0.6F));
    CHECK(desk.route() == full);
    CHECK(desk.find(".message").size() == 1);
}

VIPER_TEST("planner: the right button opens a menu for a steerpoint, on the map and in the table") {
    for (const Window& window : {kUsual, kSmall}) {
        Desk desk{window, with_route(example())};
        desk.right_click(desk.middle_of("stpt .number", 4));
        CHECK(desk.text_of("stpt.on .number") == "5");
        CHECK(desk.find("#actions item .in.on").size() == 1);
        desk.choose("Target");
        CHECK(desk.find("#actions").empty());
        CHECK(desk.route()[4].kind == Kind::Target);

        desk.right_click(desk.middle_of("stpt .course", 4));
        desk.choose("Speed");
        CHECK(desk.field_is_over("stpt .speed", 4));
        desk.write("480");
        (void)desk.press({kEnter});
        desk.settle();
        CHECK(desk.route()[4].speed_kt == 480.0);
        desk.right_click(desk.middle_of("stpt .number", 4));
        desk.choose("Clear the speed");
        CHECK(!desk.route()[4].speed_kt);

        const mission::Route before = desk.route();
        desk.right_click(desk.middle_of("stpt .number", 4));
        desk.choose("Insert before");
        CHECK(desk.route().size() == 15 && desk.route()[5] == before[4]);
        CHECK(desk.text_of("stpt.on .number") == "5");
        desk.right_click(desk.middle_of("stpt .number", 4));
        desk.choose("Delete 5");
        CHECK(desk.route() == before);
        desk.right_click(desk.middle_of("stpt .number", 4));
        desk.choose("Start in the air here");
        CHECK(desk.menu.planner()->in_the_air_at() == 4);

        // With keys: to Target and back out. What is below does not hear them.
        desk.settle();
        CHECK(desk.press({Rml::Input::KI_SPACE}) == Choice::None);
        desk.settle();
        CHECK(!desk.find("#actions").empty());
        CHECK(desk.press({kDelete, kEsc}) == Choice::None);
        desk.settle();
        CHECK(desk.find("#actions").empty());
        CHECK(desk.route() == before);
        (void)desk.press({Rml::Input::KI_SPACE});
        desk.settle();
        (void)desk.press({kDown, kEnter});
        desk.settle();
        CHECK(desk.route()[4].kind == Kind::Initial);

        // All of the menu is in the window, also at its lower edge.
        desk.right_click(desk.middle_of("stpt .number", 7));
        Rml::Element* const menu = desk.find("#actions").at(0);
        const Rml::Vector2f end = menu->GetAbsoluteOffset(Rml::BoxArea::Border) +
                                  menu->GetBox().GetSize(Rml::BoxArea::Border);
        CHECK(end.y <= static_cast<float>(window.height));
        // The first one cannot be deleted.
        desk.right_click(desk.middle_of("stpt .number", 0));
        CHECK(desk.find("#actions item").size() == 3);
    }
}

VIPER_TEST("planner: the right button on the map") {
    Desk desk{kUsual};
    desk.click(desk.on_map(0.39F, 0.2F));
    desk.settle();
    desk.click(desk.on_map(0.63F, 0.2F));
    desk.settle();
    desk.right_click(desk.on_map(0.51F, 0.2F));
    CHECK(desk.route().size() == 3);  // it only asks
    desk.choose("Insert between 2 and 3");
    CHECK(desk.route().size() == 4);
    CHECK((desk.pixel_of(desk.route()[2]) - desk.on_map(0.51F, 0.2F)).Magnitude() < 2.5F);

    desk.right_click(desk.on_map(0.51F, 0.7F));
    desk.choose("Move 3 here");
    CHECK((desk.pixel_of(desk.route()[2]) - desk.on_map(0.51F, 0.7F)).Magnitude() < 2.5F);
    desk.right_click(desk.on_map(0.59F, 0.8F));
    desk.choose("Add at the end");
    CHECK(desk.route().size() == 5);
    CHECK((desk.pixel_of(desk.route()[4]) - desk.on_map(0.59F, 0.8F)).Magnitude() < 2.5F);
    desk.right_click(desk.pixel_of(desk.route()[1]));
    desk.choose("Delete 2");
    CHECK(desk.route().size() == 4);

    // A click beside the menu closes it and adds nothing; the next one counts again.
    desk.right_click(desk.on_map(0.43F, 0.6F));
    desk.click(desk.on_map(0.35F, 0.9F));
    desk.settle();
    CHECK(desk.find("#actions").empty());
    CHECK(desk.route().size() == 4);
    desk.click(desk.on_map(0.35F, 0.9F));
    desk.settle();
    CHECK(desk.route().size() == 5);
}

VIPER_TEST("planner: stores are hung one by one") {
    for (const Window& window : {kUsual, kSmall}) {
        Desk desk{window, with_route(example())};
        const auto stores = [&desk] {
            return desk.menu.planner()->plan().flight.stores.value_or("");
        };
        constexpr std::size_t kMerlin = 9;  // the first slot of each row
        constexpr std::size_t kTank = 18;
        const auto click_slot = [&desk](std::size_t slot) {
            desk.click(desk.middle_of("#loadout .slot", slot));
            desk.settle();
        };
        desk.click(desk.middle_of("#stores", 0));
        desk.settle();
        CHECK(desk.find("#loadout .slot").size() == 27);
        CHECK(desk.find("#loadout .slot.possible").size() == 14);
        click_slot(1);
        click_slot(kMerlin + 8);
        click_slot(kTank + 3);
        CHECK(stores() == "-,kestrel,-,tank370,-,-,-,-,merlin");
        CHECK(desk.find("#loadout .slot.on").size() == 3);
        // However much hangs there, the words stay in the panel.
        const auto right_of = [&desk](const char* what) {
            Rml::Element* const e = desk.find(what).at(0);
            return e->GetAbsoluteOffset(Rml::BoxArea::Border).x +
                   e->GetBox().GetSize(Rml::BoxArea::Border).x;
        };
        CHECK(right_of("#stores") <= right_of("#loadout") + 0.5F);
        click_slot(kMerlin + 1);  // in place of the Kestrel
        CHECK(stores() == "-,merlin,-,tank370,-,-,-,-,merlin");
        click_slot(kTank);  // not on the tip
        click_slot(4);      // and nothing below the belly
        CHECK(stores() == "-,merlin,-,tank370,-,-,-,-,merlin");
        click_slot(kMerlin + 1);  // off again
        CHECK(stores() == "-,-,-,tank370,-,-,-,-,merlin");

        // Keys are for the slots now, not for the steerpoints below.
        CHECK(desk.press({kDelete, kRight, kEnter}) == Choice::None);
        CHECK(desk.route().size() == 14);
        CHECK(desk.press({kEsc}) == Choice::None);
        desk.settle();
        CHECK(desk.find("#loadout").empty());
        desk.click(desk.middle_of("#stores", 0));
        desk.settle();
        desk.click(desk.middle_of("#loadout key", 0));
        desk.settle();
        CHECK(stores() == "-,-,-,-,-,-,-,-,-");
        desk.click(desk.middle_of("#loadout key", 1));
        desk.settle();
        CHECK(desk.find("#loadout").empty());
        CHECK(desk.text_of("#stores") == "Clean");
        desk.ctrl(Rml::Input::KI_Z);
        CHECK(stores() != "-,-,-,-,-,-,-,-,-");
    }
}
