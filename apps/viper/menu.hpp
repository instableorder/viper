// The menus around flying: the main menu with its flying schedule, the pause
// menu, and a cover while the world around a new flight loads. They only show
// and ask: the main loop takes what the user chose and does it.
//
// The screens are main_menu.rml, pause.rml and cover.rml in data/ui. They work
// with the mouse, and with the arrows, Enter and Esc.
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <filesystem>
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
    enum class Screen : std::uint8_t { None, Main, Pause, Cover };
    enum class Choice : std::uint8_t { None, Fly, Resume, Again, End, Controls, Exit };

    // `data`: the data directory. The context must outlive the menu; it takes
    // one menu at a time.
    Menu(Rml::Context& context, const std::filesystem::path& data,
         std::vector<ScheduledFlight> schedule);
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
    void close();
    [[nodiscard]] Screen screen() const noexcept { return screen_; }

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
    std::array<Rml::ElementDocument*, 4> documents_{};  // by Screen
    Screen screen_ = Screen::None;
    bool hidden_ = false;
    Choice choice_ = Choice::None;
    // What the screens show.
    std::vector<ScheduledFlight> schedule_;
    int selected_ = 0;
    std::string problem_;
    std::string time_;
    std::string flown_;
};

}  // namespace viper::app
