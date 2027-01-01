// The pilot's view (M5): where the camera is and where it looks, and the
// Scene handed to the renderer each frame. Presentation only: it reads the
// interpolated jet view and never writes sim state (DR-02).
//
// Cockpit camera: the design eye point fixed in the aircraft plus the head
// (mouse look, the keypad or OpenTrack). Free camera (--view): a fixed
// geodetic position and direction, for screenshots and terrain checks.
//
// VR (--vr): two views, one per eye, from the headset's eye poses. The
// seated origin (where the head was at the last recentre, turned to face
// forward) is put at the design eye, so the pilot sits where the F-16's
// design eye is; keypad 5 recentres.
#pragma once

#include "opentrack.hpp"

#include <viper/avionics/navigation.hpp>
#include <viper/flight/flight.hpp>
#include <viper/render/renderer.hpp>
#include <viper/sim/geo.hpp>
#include <viper/xr/xr.hpp>

#include <array>
#include <optional>

namespace viper::app {

struct FreeCamera {
    double lat_deg = 0.0, lon_deg = 0.0;
    double alt_ft = 0.0;  // above mean sea level, roughly (ellipsoid - 30 m in Nevada)
    double heading_deg = 0.0, pitch_deg = 0.0;
    double roll_deg = 0.0;  // right side down +
};

// Where a view's camera is and looks.
[[nodiscard]] FreeCamera free_camera(const render::SceneView& v);

struct Head {
    double yaw_deg = 0.0;    // right +
    double pitch_deg = 0.0;  // up +
    double roll_deg = 0.0;   // right wing down +
    sim::Vec3 offset{};      // metres in body axes from the design eye
};

// How the pilot sits, from the design eye, and how large the world feels in the headset.
struct Seat {
    double forward_cm = 0.0;
    double up_cm = 0.0;
    // Above 100 the eyes are closer together and the head moves less, so that everything
    // seems larger and as much farther away; what is far off looks the same.
    double vr_world_percent = 100.0;
};

class ViewControl {
public:
    // Design eye point relative to the flight model's reference point, body
    // axes (x forward, y right, z down), metres. An estimate: about 3.55 m
    // aft of the radome tip (the canopy peak in the three-view of NASA
    // TP-1538, figure 2), with the reference point 8.54 m aft of the radome
    // tip and 0.15 m below the thrust line; the eye about 0.85 m above the
    // thrust line. The cockpit model's pt_eye_design point will replace it.
    static constexpr sim::Vec3 kDesignEye{5.0, 0.0, -1.0};
    // The eye in use: kDesignEye, or a cockpit model's pt_eye_design.
    sim::Vec3 design_eye = kDesignEye;
    Seat seat;

    double vfov_deg = 70.0;
    double default_vfov_deg = 70.0;
    std::optional<FreeCamera> free;
    Head head;       // mouse and keypad
    HeadPose track;  // OpenTrack, added on top
    bool tracking = false;
    // VR: the head pose (runtime's LOCAL space) taken as the design eye,
    // looking forward. Empty: take the next valid one.
    std::optional<xr::Pose> vr_origin;

    // Mouse look (relative motion in pixels) and zoom (wheel steps).
    void look(double dx_px, double dy_px);
    void zoom(double steps);
    // Keypad slew for a frame of dt seconds: dx, dy in -1..1.
    void slew(double dx, double dy, double dt);
    void centre();

    // The scene for this frame. `destination`: for the HUD's steering, nullopt without a
    // route. With `eyes` (VR): one view per eye.
    void build(const flight::JetView& jet, const std::optional<avionics::Destination>& destination,
               double aspect, render::Scene& scene,
               const std::array<xr::EyeView, 2>* eyes = nullptr) const;
    // VR: set the seated origin from the two eyes' poses (between them, yaw only).
    void set_vr_origin(const std::array<xr::EyeView, 2>& eyes);
};

// A model `metres` ahead, `up_deg` above the middle of the view: level, its nose
// turned 135 degrees from the line of sight towards the viewer's left, so that
// it shows its front left.
[[nodiscard]] render::ModelInstance ahead_of(const render::SceneView& v, render::ModelId model,
                                             double metres, double up_deg);

// The eyes of a headset nobody wears (--two-eyes): each sees 94 degrees across and 96 down, as in
// the one Viper is flown with.
[[nodiscard]] std::array<xr::EyeView, 2> headset_eyes(double pitch_deg, double roll_deg);

// The eyes with the head's pitch and roll taken out, turned about the point between them.
[[nodiscard]] std::array<xr::EyeView, 2> level_eyes(std::array<xr::EyeView, 2> eyes);

// The cockpit displays (MFDs, DED) for this frame into scene.displays;
// none without a cockpit. `utc_days`: days since J2000.0 (the DED's clock).
// `jet`: the published jet view. `in_game`: false only for the testbed —
// the left MFD then shows the placeholder; in game it shows the FCR page:
// the radar's Track as a blip, the search state without one (review 189
// m1; the slice's radar is always on in game).
// `destination`: the steerpoint whose number the DED shows, and with `about_it` what else
// there is to know about it; without a route it is always steerpoint 1.
// `ev100`: the exposure in use, which their brightness follows.
void build_displays(double utc_days, const flight::JetView& jet, bool in_game,
                    const std::optional<avionics::Destination>& destination, bool about_it,
                    double ev100, render::Scene& scene);

// Days since J2000.0 parsed from "YYYY-MM-DDTHH:MM" (UTC); nullopt if malformed.
[[nodiscard]] std::optional<double> parse_utc(std::string_view text);

}  // namespace viper::app
