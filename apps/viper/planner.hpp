// The mission planner: a route is drawn on the map and edited in a table beside it. The screen is
// planner.rml in data/ui, one of the menu's (menu.hpp); what one can do to a plan is
// mission::PlanEditor's.
//
// With the mouse: a click on the map adds a steerpoint after the selected one, and steerpoints can
// be dragged. A click on a value in the table is for typing another one. Keys: the arrows select,
// Enter types, Tab and the arrows lead from value to value; Ins, Del, Ctrl+Z, Ctrl+Y, + and -.
#pragma once

#include "plan_check.hpp"

#include <viper/fight/flight_world.hpp>
#include <viper/map/projection.hpp>
#include <viper/mission/plan.hpp>
#include <viper/ui/map_element.hpp>

#include <RmlUi/Core/DataModelHandle.h>
#include <RmlUi/Core/EventListener.h>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <functional>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace Rml {
class Context;
class Element;
class ElementDocument;
class ElementFormControlInput;
}  // namespace Rml

namespace viper::app {

class Planner final : private ui::MapListener, private Rml::EventListener {
public:
    // `common`: time, wind and stores of the flight, and the route to begin with, if it has one.
    // `choose`: hears what one chose: "fly-plan" or "back".
    Planner(Rml::Context& context, const std::filesystem::path& data, const fight::Start& common,
            std::function<void(std::string_view)> choose);
    Planner(const Planner&) = delete;
    Planner& operator=(const Planner&) = delete;
    Planner(Planner&&) = delete;
    Planner& operator=(Planner&&) = delete;
    ~Planner() override;

    // The screen after it was loaded, and null before it goes.
    void attach(Rml::ElementDocument* document);
    // The screen was opened. `problem`: why the flight could not begin, if it could not.
    void opened(std::string problem);
    // Once a frame while it is open.
    void update();
    // `elevation_m`: of the ground there, above the sea.
    void show_cursor(const std::optional<map::Position>& at, double elevation_m);

    [[nodiscard]] const mission::Plan& plan() const noexcept { return editor_.plan(); }
    // The steerpoint at which the flight begins, from 0; nullopt: on the runway.
    [[nodiscard]] std::optional<std::size_t> in_the_air_at() const noexcept;
    // Held keys repeat then.
    [[nodiscard]] bool typing() const noexcept { return !typed_.empty(); }
    // Until what the flight model says about the plan shows, for pictures and tests.
    void wait_for_check();

private:
    struct Line {
        std::string number;
        std::string name;
        std::string altitude;
        std::string speed;
        std::string course;
        std::string miles;
        std::string time;
        std::string kind;
        bool own_speed = false;
        bool own_time = false;
        bool bad = false;
    };
    struct Remark {
        bool warning = false;
        std::string text;
    };

    void ground_clicked(const map::Position& at) override;
    void waypoint_pressed(std::size_t i) override;
    void waypoint_dragged(std::size_t i, const map::Position& to) override;
    void waypoint_dropped() override;
    void ProcessEvent(Rml::Event& event) override;

    void bind();
    void key(int identifier, bool ctrl);
    void select(std::size_t i);
    void insert(const mission::Place& at);
    void insert_ahead();
    void next_kind();
    // After something was done with a key: the selected line has them again.
    void done(bool changed);

    // `what`: as the key of mission::set_value().
    void type(std::size_t i, const std::string& what);
    void type_next(int identifier);
    [[nodiscard]] bool typed(bool keep_if_wrong);
    void leave_field();
    [[nodiscard]] Rml::Element* line(std::size_t i) const;
    [[nodiscard]] Rml::ElementFormControlInput* field() const;
    [[nodiscard]] ui::MapElement* map() const;

    void refresh();
    void show_on_map(const mission::Timetable& table);
    void show_scale();

    Rml::Context& context_;
    std::function<void(std::string_view)> choose_;
    Rml::ElementDocument* document_ = nullptr;
    Rml::DataModelHandle model_;
    flight::Spawn spawn_;
    mission::PlanEditor editor_;
    PlanCheck check_;
    std::uint64_t asked_;      // the revision that was last asked about
    std::vector<bool> bad_;    // by leg, as of the last answer
    std::string typed_;        // what is being typed, or empty
    std::string type_wanted_;  // with the next update
    bool changed_ = true;      // since refresh()
    bool fit_ = true;          // the map to the route
    bool reveal_ = false;      // the selected line, if it is out of sight
    bool focus_ = false;       // the same line gets the keys
    bool air_wanted_ = false;

    // What the screen shows.
    std::vector<Line> lines_;
    int selected_ = 0;
    std::vector<Remark> remarks_;
    bool has_warning_ = false;
    std::string message_;
    std::string selected_number_;
    std::string selected_name_;
    std::string position_;
    std::string date_;
    std::string takeoff_;
    std::string wind_;
    std::string stores_;
    std::string total_miles_;
    std::string total_time_;
    std::string cursor_;
    std::string cursor_elevation_;
    std::string cursor_from_;
    int scale_miles_ = 0;
    bool can_undo_ = false;
    bool in_the_air_ = false;
};

}  // namespace viper::app
