// F-16 head-up display symbology, first version (M5): the symbols needed to
// fly and land. Layout and behaviour follow public descriptions of the F-16
// HUD (flight manual style descriptions in AFMAN 11-2F-16 and public photos);
// sizes and positions are approximations until checked against better
// public sources. No artwork from other simulators.
//
// Everything is in HUD angles: azimuth (right +) and elevation (up +) in
// degrees from the aircraft's x axis (the fuselage reference line). The HUD
// is collimated: a symbol at a given angle overlies the same direction in
// the world whatever the pilot's head position, so the renderer projects
// these angles as directions at infinity.
//
// build() is pure: the same input gives the same lines and readouts. The
// readouts are what the digits show, so tests can compare them with the
// flight model.
#pragma once

#include <viper/mission/steering.hpp>
#include <viper/sim/vec.hpp>

#include <array>
#include <optional>
#include <string>
#include <vector>

namespace viper::hud {

struct Input {
    sim::Vec3 ecef{};      // aircraft position
    sim::Quat attitude{};  // body -> ECEF
    sim::Vec3 velocity{};  // relative to the Earth, ECEF axes, m/s
    double cas = 0.0;      // m/s
    double mach = 0.0;
    double altitude = 0.0;  // m above mean sea level
    double nz = 1.0;        // g
    double alpha_deg = 0.0;
    double heading = 0.0;  // rad, true
    bool gear_down = true;
    // The rail seeker holds a lock (W10b P4b): the boxed LOCK cue. The HUD
    // carries the lock state, not the head's direction — JetView has no
    // seeker axis — so the cue is an annunciator, not a target symbol.
    bool seeker_locked = false;
    // The radar's lock picture (crude-fight slice, row 21): the target's
    // ECEF position while the FCR holds a Track (the jet's Designation,
    // JetView::has_target), and the shoot cue — the shot valid per the
    // release rule (JetView::shoot_cue, F16Vehicle::shot_ready): master arm,
    // a weapon on the selected station and the weapon's own lock. has_target
    // false: no target symbols at all. The shoot cue is its own annunciator
    // and does not need the target in the field (an IR lock alone can raise
    // it).
    bool has_target = false;
    sim::Vec3 target_ecef{};
    bool shoot_cue = false;
    // The way to the selected steerpoint and its number; nullopt: no route, no symbols.
    // A circle with a tail beside the flight path marker says how far to roll: on the
    // marker, the bank is right, and in level flight one is on course. Its tail points to
    // the steerpoint, seen from above with the nose up. A diamond marks the steerpoint in
    // the world; lower right are the time and the distance to it.
    std::optional<mission::Steering> steering;
    int steerpoint = 0;
};

// The combiner's instantaneous field of view.
struct Field {
    double az_min = -15.0, az_max = 15.0;  // deg
    double el_min = -15.0, el_max = 5.0;   // deg
};

// Digits shown, at display resolution.
struct Readouts {
    int airspeed_kt = 0;  // calibrated, 1 kt
    int altitude_ft = 0;  // barometric (standard), 10 ft
    int heading_deg = 0;  // true, 1 deg, 0..359
    double mach = 0.0;    // 0.01
    double g = 0.0;       // 0.1
    double alpha = 0.0;   // deg, 0.1
    // The slant range to the tracked target, NM at 0.1; 0: no target
    // picture — no target, or one behind the pilot (body x <= 0). A target
    // off to the side still reads its range: its symbols fall outside the
    // field and the shader clips them, but the digits stay (review 189 m2).
    double target_range_nm = 0.0;
    std::string time_to_go;  // "001:43", minutes and seconds; empty without a route
    std::string distance;    // "012>04", whole miles gone to steerpoint 4
};

struct Point {
    double az = 0.0;
    double el = 0.0;
};

struct Segment {
    Point a, b;
};

struct Frame {
    Field field;
    Readouts readouts;
    Point fpm;      // flight path marker centre
    Point horizon;  // where the horizon line crosses the ladder centre
    Point cue;      // the steering cue's circle, with Input::steering
    std::vector<Segment> lines;
};

[[nodiscard]] Frame build(const Input& in, const Field& field = {});

// Unit direction in body axes (x forward, y right, z down) for HUD angles, and back.
[[nodiscard]] sim::Vec3 direction(Point p) noexcept;
[[nodiscard]] Point angles(const sim::Vec3& body_dir) noexcept;

// The target picture's geometry, from the jet's pose to the target's ECEF
// position: the target's direction in body axes (x forward, y right, z
// down) and the slant range in NM. One computation for the HUD's target
// box — drawn at angles() of the direction, gated on body x > 0, in front
// of the pilot — and the FCR page's blip — placed by the bearing, atan2 of
// body y and x — so the two pictures cannot disagree about where the target
// is (review 189 m3). Pure: reads only its arguments.
struct TargetBearingRange {
    sim::Vec3 body{};       // jet -> target, body axes
    double range_nm = 0.0;  // slant range
};
[[nodiscard]] TargetBearingRange target_bearing_range(const sim::Vec3& ecef,
                                                      const sim::Quat& attitude,
                                                      const sim::Vec3& target_ecef) noexcept;

// Stroke text: appends the segments of `text` with its baseline-left corner
// at `at` (anchor 0 left, 0.5 centre, 1 right), `height` degrees tall.
void text(std::vector<Segment>& out, Point at, const std::string& text, double height,
          double anchor = 0.0);
[[nodiscard]] double text_width(const std::string& text, double height) noexcept;

}  // namespace viper::hud
