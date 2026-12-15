// The pilot's view (M5): where the camera is and where it looks, and the
// Scene handed to the renderer each frame. Presentation only: it reads the
// interpolated jet view and never writes sim state (DR-02).
//
// Cockpit camera: the design eye point fixed in the aircraft plus the head
// (mouse look, the keypad or OpenTrack). Free camera (--view): a fixed
// geodetic position and direction, for screenshots and terrain checks.
#pragma once

#include "opentrack.hpp"

#include <viper/flight/flight.hpp>
#include <viper/render/renderer.hpp>
#include <viper/sim/geo.hpp>

#include <optional>

namespace viper::app {

struct FreeCamera {
    double lat_deg = 0.0, lon_deg = 0.0;
    double alt_ft = 0.0;  // above mean sea level, roughly (ellipsoid - 30 m in Nevada)
    double heading_deg = 0.0, pitch_deg = 0.0;
};

struct Head {
    double yaw_deg = 0.0;    // right +
    double pitch_deg = 0.0;  // up +
    double roll_deg = 0.0;   // right wing down +
    sim::Vec3 offset{};      // metres in body axes from the design eye
};

class ViewControl {
public:
    // Design eye point relative to the flight model's reference point, body
    // axes (x forward, y right, z down), metres. An estimate from public
    // F-16 side views: about 3.6 m ahead of the centre of gravity and 0.95 m
    // above the fuselage reference line.
    static constexpr sim::Vec3 kDesignEye{3.6, 0.0, -0.95};

    double vfov_deg = 70.0;
    double default_vfov_deg = 70.0;
    std::optional<FreeCamera> free;
    Head head;       // mouse and keypad
    HeadPose track;  // OpenTrack, added on top
    bool tracking = false;

    // Mouse look (relative motion in pixels) and zoom (wheel steps).
    void look(double dx_px, double dy_px);
    void zoom(double steps);
    // Keypad slew for a frame of dt seconds: dx, dy in -1..1.
    void slew(double dx, double dy, double dt);
    void centre();

    // The scene for this frame.
    void build(const flight::JetView& jet, double aspect, render::Scene& scene) const;
};

// Days since J2000.0 parsed from "YYYY-MM-DDTHH:MM" (UTC); nullopt if malformed.
[[nodiscard]] std::optional<double> parse_utc(std::string_view text);

}  // namespace viper::app
