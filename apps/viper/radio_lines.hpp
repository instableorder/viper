// What the wingmen have just said (viper/ai/radio.hpp), as text at the top of the window.
#pragma once

#include <viper/sim/world.hpp>

#include <string>
#include <vector>

namespace viper::app {

// The calls of the last seconds, the oldest first.
[[nodiscard]] std::vector<std::string> radio_lines(const sim::World& world);

// Between ImGui's NewFrame and Render.
void draw_radio(const std::vector<std::string>& lines);

}  // namespace viper::app
