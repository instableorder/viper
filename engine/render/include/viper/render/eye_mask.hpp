// The hidden-area mask: the parts of a headset eye's image its lenses never
// show, as a triangle list. A vertex is on the z = -1 plane of the eye's view
// space (x right, y up), so its coordinates are tangents like render::Fov's.
#pragma once

#include <viper/render/math.hpp>

#include <span>

namespace viper::render {

// Where a mask vertex lands in clip space (x, y at w = 1; y down).
[[nodiscard]] float2 eye_mask_position(const Fov& fov, float2 vertex) noexcept;

// The share (0..1) of an eye's image the triangles cover. They must not
// overlap each other; parts outside the image do not count.
[[nodiscard]] double eye_mask_hidden_share(std::span<const float2> triangles,
                                           const Fov& fov) noexcept;

}  // namespace viper::render
