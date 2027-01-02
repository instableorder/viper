// The view from outside (V): a camera behind another aircraft that turns with it and can be
// swung around it. Each press goes on: the wingmen, the bandits, back to the cockpit.
//
// Presentation only: it reads the published entities and never touches the sim.
#pragma once

#include "free_camera.hpp"

#include <viper/sim/presentation.hpp>

#include <cstdint>
#include <span>

namespace viper::app {

class ChaseCamera {
public:
    // The next aircraft after the one it follows; none after the last. `player` is left out.
    void next(std::span<const sim::EntityPose> entities, std::uint64_t player);
    void stop() { target_ = 0; }
    [[nodiscard]] bool on() const noexcept { return target_ != 0; }

    // A mouse drag in pixels, wheel steps, and back to behind the aircraft.
    void orbit(double dx_px, double dy_px);
    void zoom(double steps);
    void home();

    // Moves the camera for a frame of dt seconds. Stops when the aircraft is gone.
    void follow(std::span<const sim::EntityPose> entities, double dt);
    [[nodiscard]] const FreeCamera& camera() const noexcept { return camera_; }

private:
    std::uint64_t target_ = 0;  // entity id, 0: in the cockpit
    bool settled_ = false;      // heading_ is the aircraft's
    double heading_ = 0.0;      // rad true: the aircraft's, a little late
    double around_ = 0.0;       // rad, from behind it to the right
    double above_ = 0.0;        // rad
    double distance_ = 0.0;     // m
    FreeCamera camera_;
};

}  // namespace viper::app
