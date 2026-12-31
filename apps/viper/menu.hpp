// The menus around flying: the main menu with its flying schedule, the pause
// menu, the map, which both of them open, and a cover while the world around a new
// flight loads. They only show and ask: the main loop takes what the user chose and
// does it.
//
// The screens are main_menu.rml, pause.rml, map.rml and cover.rml in data/ui. They
// work with the mouse, and with the arrows, Enter and Esc.
#pragma once

#include <viper/map/relief.hpp>
#include <viper/ui/map_element.hpp>

#include <array>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <optional>
#include <string>
#include <vector>

namespace Rml {
class Context;
class ElementDocument;
}  // namespace Rml

namespace viper::app {

// A line of the flying schedule: a flight that the main menu offers.
struct ScheduledFlight {
    std::string time;  // Z
    std::string callsign;
    std::string mission;
    std::string start;
    std::string stores;
};

class Menu {
public:
    enum class Screen : std::uint8_t { None, Main, Pause, Cover, Map };
    enum class Choice : std::uint8_t { None, Fly, Resume, Again, End, Controls, Exit, Map, Back };

    // `data`: the data directory. The context must outlive the menu; it takes
    // one menu at a time. So must the relief; without one there is no map.
    Menu(Rml::Context& context, const std::filesystem::path& data,
         std::vector<ScheduledFlight> schedule, viper::map::Relief* relief);
    Menu(const Menu&) = delete;
    Menu& operator=(const Menu&) = delete;
    Menu(Menu&&) = delete;
    Menu& operator=(Menu&&) = delete;
    ~Menu();

    // False: a screen cannot be loaded (logged).
    [[nodiscard]] bool ok() const noexcept;

    // `problem`: why the last flight could not begin, if it could not.
    void show_main(std::string problem = {});
    // `time`: of the day, Z. `flown`: since the flight began.
    void show_pause(std::string time, std::string flown);
    void show_cover();
    // Over the screen that is open, and back to it.
    void show_map();
    void leave_map();
    void close();
    [[nodiscard]] Screen screen() const noexcept { return screen_; }
    // The same, but for the map the screen it was opened from.
    [[nodiscard]] Screen screen_below() const noexcept {
        return screen_ == Screen::Map ? below_map_ : screen_;
    }

    // Where the mouse is on the map, if it is, and the ground there, metres above the sea.
    [[nodiscard]] std::optional<viper::map::Position> under_mouse() const;
    void show_position(std::optional<viper::map::Position> at, double elevation_m);

    // Out of sight, but still open: something else is in front.
    void set_hidden(bool hidden);

    // What the user chose since the last call, and the line of the schedule that
    // is selected.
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

    Rml::Context& context_;
    std::filesystem::path folder_;
    std::array<Rml::ElementDocument*, 5> documents_{};  // by Screen
    Screen screen_ = Screen::None;
    Screen below_map_ = Screen::None;
    std::optional<viper::ui::MapInstancer> maps_;  // makes the elements <map>
    bool hidden_ = false;
    Choice choice_ = Choice::None;
    // What the screens show.
    std::vector<ScheduledFlight> schedule_;
    int selected_ = 0;
    std::string problem_;
    std::string time_;
    std::string flown_;
    bool has_map_ = false;
    std::string position_;
    std::string elevation_;
};

}  // namespace viper::app
