// The mission planner: a route is drawn on the map and edited in a table beside it. The screen is
// planner.rml in data/ui, one of the menu's (menu.hpp); what one can do to a plan is
// mission::PlanEditor's.
//
// With the mouse: a click on the map adds a steerpoint after the selected one, and steerpoints can
// be dragged. A click on a leg puts one in between, and a leg that is dragged bends there. The
// right button opens a menu, on the map and in the table. A click on a value in the table is for
// typing another one. Keys: the arrows select, Enter types, Tab and the arrows lead from value to
// value, Tab also to what is above and below; Ins, Del, Ctrl+Z, Ctrl+Y, + and -, and Space for the
// menu.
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
    // `common`: the date of the flight, and what to begin with: time, wind and stores, and the
    // route, if it has one.
    // `choose`: hears what one chose: "fly-plan" or "back".
    // `theatre`: its directory. `plans`: the folder where plans are kept, empty for none.
    Planner(Rml::Context& context, const std::filesystem::path& data,
            const std::filesystem::path& theatre, const std::filesystem::path& plans,
            const fight::Start& common, std::function<void(std::string_view)> choose);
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
    // Keeps the plan as "Last flown", so that it is there the next time.
    void keep_as_last_flown();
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
        bool bad = false;  // the speed
        bool low = false;  // the leg goes through the ground
    };
    struct Remark {
        bool warning = false;
        std::string text;
    };

    // A line of the menu that the right button opens.
    struct Action {
        std::string text;
        std::string sign;    // before it, or empty
        bool on = false;     // how it is
        bool apart = false;  // from what is above it
        std::function<void()> act;
    };
    // The places for one kind of store.
    struct Slot {
        bool possible = false;
        bool on = false;
    };
    struct StoreRow {
        std::string name;
        std::vector<Slot> slots;  // by station
    };

    // Over the table.
    enum class Choosing : std::uint8_t { Nothing, Stores, Plan };

    void ground_clicked(const map::Position& at) override;
    bool leg_pulled(std::size_t from, const map::Position& at) override;
    void menu_wanted(const ui::MapSpot& spot) override;
    void waypoint_pressed(std::size_t i) override;
    void waypoint_dragged(std::size_t i, const map::Position& to) override;
    void waypoint_dropped() override;
    void ProcessEvent(Rml::Event& event) override;

    void bind();
    void key(int identifier, bool ctrl);
    void select(std::size_t i);
    void insert(const mission::Place& at);
    void insert_ahead();
    // False if there are too many.
    bool insert_between(std::size_t from, const mission::Place& at);
    void insert_halfway(std::size_t from);
    void set_kind(mission::Steerpoint::Kind kind);
    void next_kind();
    // After something was done with a key: the selected line has them again.
    void done(bool changed);

    void choose_from(Choosing what);
    void pick(std::size_t i);
    // Hangs the store of this row on a station, or takes it away.
    void hang(std::size_t row, std::size_t station);
    void show_stores();

    void mouse_pressed(Rml::Event& event);
    void open_menu(std::vector<Action> actions, Rml::Vector2f at, bool with_keys);
    void close_menu();
    void act(std::size_t i);
    void place_menu();
    void open_line_menu(std::size_t i, Rml::Vector2f at, bool with_keys);
    [[nodiscard]] std::vector<Action> actions_for(std::size_t i);
    [[nodiscard]] std::vector<Action> actions_at(const ui::MapSpot& spot);
    void list_plans();
    void load(const std::filesystem::path& file);
    // Empty: done, else why not.
    [[nodiscard]] std::string save(const std::string& name);
    [[nodiscard]] bool write(const std::filesystem::path& file) const;

    // `what`: as the key of mission::set_value(). In the table, or what the flight begins with.
    void type(std::size_t i, const std::string& what);
    void type_flight(const std::string& what);
    void open_field(Rml::Element& cell, const std::string& what, const std::string& text);
    void type_next(int identifier);
    [[nodiscard]] bool typed(bool keep_if_wrong);
    void leave_field();
    [[nodiscard]] Rml::Element* line(std::size_t i) const;
    [[nodiscard]] Rml::ElementFormControlInput* field() const;
    [[nodiscard]] ui::MapElement* map() const;

    void refresh();
    void show_on_map(const mission::Timetable& table);
    void show_from_the_side(const mission::Timetable& table);
    void show_scale();

    Rml::Context& context_;
    std::function<void(std::string_view)> choose_;
    Rml::ElementDocument* document_ = nullptr;
    Rml::DataModelHandle model_;
    std::filesystem::path examples_;
    std::filesystem::path plans_;
    flight::Spawn spawn_;  // as the plan says
    mission::PlanEditor editor_;
    PlanCheck check_;
    std::string name_;                          // of the plan, once it has one
    mission::Plan saved_;                       // as its file has it
    std::string write_over_;                    // asked whether to, for this name
    std::vector<std::filesystem::path> files_;  // that one can pick from
    std::vector<PlanCheck::LegGround> legs_;    // as of the last answer, as bad_
    std::vector<ui::ProfileGround> ground_;     // the same
    std::uint64_t answered_ = 0;                // the revision of that
    std::uint64_t asked_;                       // the revision that was last asked about
    std::vector<bool> bad_;                     // by leg, as of the last answer
    std::string typed_;                         // what is being typed, or empty
    std::string type_wanted_;                   // with the next update
    bool changed_ = true;                       // since refresh()
    bool fit_ = true;                           // the map to the route
    bool reveal_ = false;                       // the selected line, if it is out of sight
    bool focus_ = false;                        // the same line gets the keys
    bool air_wanted_ = false;
    Choosing choosing_ = Choosing::Nothing;
    bool focus_choice_ = false;  // the one that is on, or the first, gets the keys
    Rml::Vector2f mouse_;        // where a button was pressed last, pixels
    bool menu_wanted_ = false;   // to be placed, once it has its size
    bool menu_keys_ = false;     // it was opened with a key

    // What the screen shows.
    std::vector<Line> lines_;
    int selected_ = 0;
    std::vector<Remark> remarks_;
    bool has_warning_ = false;
    std::string title_;
    bool can_save_ = false;
    std::string message_;
    std::vector<std::string> choices_;
    int chosen_ = -1;
    bool choosing_stores_ = false;
    std::vector<StoreRow> store_rows_;
    std::vector<Action> actions_;  // none: no menu
    std::string selected_number_;
    std::string selected_name_;
    std::string position_;
    std::string leg_;
    std::string highest_;
    std::string clearance_;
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
