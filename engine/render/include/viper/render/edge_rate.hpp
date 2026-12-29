// Where a headset's picture is shaded more coarsely (src/edge_rate.hpp): the pure part.
#pragma once

#include <cstdint>

namespace viper::render {

// How coarse a place of an eye's view is shaded, as VK_KHR_fragment_shading_rate has it: 0 each
// pixel for itself, 1 and 4 two at a time, one above or beside the other, 5 four. `x`, `y`:
// tangents, right and down.
[[nodiscard]] std::uint8_t edge_rate_at(double x, double y, double edge, double sharp) noexcept;

}  // namespace viper::render
