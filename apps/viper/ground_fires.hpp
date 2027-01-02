// Fires on the ground: to look at (--fires, --fire), and where aircraft have crashed. How they look
// is the renderer's (render::GroundFire).
#pragma once

#include <viper/render/renderer.hpp>
#include <viper/sim/vec.hpp>
#include <viper/world/environment.hpp>

#include <span>
#include <vector>

namespace viper::app {

struct FirePlace {
    double latitude = 0.0;  // degrees
    double longitude = 0.0;
    double width = 20.0;  // render::GroundFire
    double soot = 1.0;
};

// In the desert outside of Las Vegas, on all sides of it.
[[nodiscard]] std::span<const FirePlace> fires_around_las_vegas() noexcept;

// Put on the ground there, as high as the sim has it.
[[nodiscard]] std::vector<render::GroundFire> light_fires(std::span<const FirePlace> places,
                                                          const world::Environment& environment);

// Burning fuel where an aircraft lies.
[[nodiscard]] render::GroundFire fire_at_wreck(const sim::Vec3& ecef,
                                               const world::Environment& environment);

// The wind may change while they burn.
void blow_on(std::span<render::GroundFire> fires, const world::Environment& environment);

}  // namespace viper::app
