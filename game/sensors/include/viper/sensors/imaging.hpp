// Imaging infrared: contrast of a ground object against the background
// under it, and the size it subtends. Pure functions, no state.
#pragma once

#include <viper/fm/table.hpp>
#include <viper/world/components.hpp>
#include <viper/world/environment.hpp>

#include <array>

namespace viper::sim {
class World;
}

namespace viper::sensors {

struct ImagingParams {                   // per seeker, from weapon data
    double sensitivity = 0.0;            // contrast needed to lock
    double min_angle = 0.0;              // rad: Signature.size / range must reach this
    std::array<double, 7> background{};  // level by SurfaceKind
    fm::Table1 sun_factor;               // over sun elevation (rad), clamped at the ends
    double search_radius = 0.0;          // m from the aim point a candidate may lie
    double imaging_parked_speed = 0.0;   // m/s: Air admitted only below this
};

struct ImagingEvaluation {
    bool lockable = false;
    double range = 0.0;           // m, true munition -> candidate
    double measured_range = 0.0;  // m, from seeker height and depression angle
    double contrast = 0.0;        // sun_factor * |heat - background|
    double sun_factor = 0.0;      // the table value at the current sun elevation
    double required = 0.0;        // the sensitivity, for telemetry
};

// Lockability of one candidate: line of sight, size / range >= min_angle,
// Air only below imaging_parked_speed, and contrast
// sun_factor * |heat - background(surface)| >= sensitivity. The sun factor
// comes from the sun elevation (env.sun_direction against local up at the
// sensor) through the sun_factor table. measured_range assumes the target
// sits on the surface: seeker_height / sin(depression angle), falling back
// to the true range when the seeker is at the surface or looking level.
[[nodiscard]] ImagingEvaluation imaging_evaluate(const world::Environment& env,
                                                 const sim::World& world, const ImagingParams& p,
                                                 const world::Kinematics& sensor,
                                                 const world::Kinematics& source,
                                                 const world::Signature& sig, double seeker_height);

}  // namespace viper::sensors
