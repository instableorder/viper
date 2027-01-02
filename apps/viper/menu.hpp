// The menus around flying: the main menu with its missions, the pause menu,
// the map of the flight, the mission planner (planner.hpp), and a cover while the world
// around a new flight loads. They only show and ask: the main loop takes what the user chose and
// does it.
//
// The screens are main_menu.rml, pause.rml, map.rml, planner.rml and cover.rml in data/ui. They
// work with the mouse, and with the arrows, Enter and Esc.
#pragma once

#include "planner.hpp"

#include <viper/fight/flight_world.hpp>
#include <viper/map/projection.hpp>
#include <viper/ui/map_element.hpp>
#include <viper/ui/profile_element.hpp>

#include <RmlUi/Core/ElementInstancer.h>
#include <array>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace Rml {
class Context;
class ElementDocument;
}  // namespace Rml

namespace viper::app {

// A flight that the main menu offers.
struct ScheduledFlight {
    std::string icon;  // runway, air or intercept (data/ui/kit.rcss)
    std::string time;  // Z
    std::string callsign;
    std::string mission;
    std::string place;  // where it begins, and something more about that
    std::string detail;
    std::string stores;
    std::string wind;
    std::string brief;
    ui::MapContent on_the_map;
};

class Menu {
public:
    enum class Screen : std::uint8_t { None, Main, Pause, Cover, Map, Planner };
    enum class Choice : std::uint8_t {
        None,
        Fly,
        Resume,
        Again,
        End,
        Controls,
        Exit,
        Map,
        Plan,
        FlyPlan,
        Back,
    };

    // `data`: the data directory. The context must outlive the menu; it takes
    // one menu at a time. `theatre`: its directory, empty for menus without a map and a
    // planner. `common`: what a planned flight has beside its plan. `plans`: see Planner.
    Menu(Rml::Context& context, const std::filesystem::path& data,
         std::vector<ScheduledFlight> schedule, const std::filesystem::path& theatre,
         const fight::Start& common = {}, const std::filesystem::path& plans = {});
    Menu(const Menu&) = delete;
    Menu& operator=(const Menu&) = delete;
    Menu(Menu&&) = delete;
    Menu& operator=(Menu&&) = delete;
    ~Menu();

    // False: a screen cannot be loaded (logged).
    [[nodiscard]] bool ok() const noexcept;

    // `problem`: why the last flight could not begin, if it could not.
    void show_main(std::string problem = {});
    // `time`: of the day, Z. `flown`: since the flight began. `crashed`: that is why it opens.
    void show_pause(std::string time, std::string flown, bool crashed = false);
    // `flight`: which one begins, null if it is none of the menu's.
    void show_cover(const ScheduledFlight* flight);
    // Over the screen that is open. `route`: of the flight.
    void show_map(std::vector<viper::ui::MapWaypoint> route);
    // `problem`: why the planned flight could not begin, if it could not.
    void show_planner(std::string problem = {});
    // From the map or the planner to where one came from.
    void go_back();
    void close();
    // Once a frame, before the context's update.
    void update();
    [[nodiscard]] Screen screen() const noexcept { return screen_; }

    // Nothing of what is behind it shows.
    [[nodiscard]] bool hides_the_world() const noexcept {
        return !hidden_ &&
               (screen_ == Screen::Main || screen_ == Screen::Map || screen_ == Screen::Planner);
    }

    // Where the mouse is on the map, if it is, and the ground there, metres above the sea.
    [[nodiscard]] std::optional<viper::map::Position> under_mouse() const;
    void show_position(std::optional<viper::map::Position> at, double elevation_m);

    // There is none without a map.
    [[nodiscard]] Planner* planner() noexcept { return planner_ ? &*planner_ : nullptr; }
    // One types into a field: held keys repeat then.
    [[nodiscard]] bool typing() const noexcept {
        return screen_ == Screen::Planner && planner_ && planner_->typing();
    }

    // Out of sight, but still open: something else is in front.
    void set_hidden(bool hidden);

    // What the user chose since the last call, and the flight that is selected.
    [[nodiscard]] Choice take_choice() noexcept;
    [[nodiscard]] std::size_t selected() const noexcept {
        return static_cast<std::size_t>(selected_);
    }

    // Read the screens and their styles again.
    void reload();

private:
    [[nodiscard]] Rml::ElementDocument* document() const noexcept;
    void load();
    void unload();
    void open(Screen screen);
    void show();
    void key(int identifier);
    void choose(std::string_view name);
    void show_selected_on_map();

    Rml::Context& context_;
    std::filesystem::path folder_;
    std::array<Rml::ElementDocument*, 6> documents_{};  // by Screen
    Screen screen_ = Screen::None;
    Screen below_map_ = Screen::None;
    std::optional<viper::ui::MapInstancer> maps_;                       // makes the elements <map>
    Rml::ElementInstancerGeneric<viper::ui::ProfileElement> profiles_;  // and <profile>
    std::optional<Planner> planner_;
    bool hidden_ = false;
    Choice choice_ = Choice::None;
    // What the screens show.
    std::vector<ScheduledFlight> schedule_;
    int selected_ = 0;
    std::string problem_;
    std::string time_;
    std::string flown_;
    bool crashed_ = false;
    std::string loading_;
    std::string loading_about_;
    bool has_map_ = false;
    std::string position_;
    std::string elevation_;
};

}  // namespace viper::app
