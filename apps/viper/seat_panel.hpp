// The seat panel (F6): where the pilot sits and, in the headset, how large the world
// feels, as sliders. Kept in a file from flight to flight. In VR it is on the monitor's
// window.
#pragma once

#include "view.hpp"

#include <filesystem>

namespace viper::app {

class SeatPanel {
public:
    // Starts with the seat in `file`, if there is one.
    SeatPanel(Seat& seat, std::filesystem::path file);

    void toggle() noexcept { open_ = !open_; }
    // Draw (when open), main thread.
    void draw();

private:
    void load();
    void save() const;

    Seat& seat_;
    std::filesystem::path file_;
    bool open_ = false;
};

}  // namespace viper::app
