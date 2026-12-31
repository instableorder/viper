// --self-test --menu: the keys of someone who tries every flight and every key
// of the menus. Each is pressed when the screen it is meant for has been there
// for a moment, and goes the way of a real one.
#pragma once

#include "menu.hpp"

#include <cstddef>
#include <cstdint>

struct SDL_Window;

namespace viper::app {

class MenuTour {
public:
    // Once per frame, with the screen that is open.
    void step(SDL_Window* window, Menu::Screen screen, double now_s, std::uint64_t frame);

    // Nothing has come of the last key for a minute.
    [[nodiscard]] bool stuck() const noexcept { return stuck_; }
    // The last key, Exit, is pressed: the game should end.
    [[nodiscard]] bool finished() const noexcept;
    [[nodiscard]] std::size_t keys_pressed() const noexcept { return next_; }

private:
    std::size_t next_ = 0;
    bool stuck_ = false;
    // When this screen came, or the last key was pressed.
    Menu::Screen screen_ = Menu::Screen::None;
    double since_s_ = 0.0;
    std::uint64_t since_frame_ = 0;
};

}  // namespace viper::app
