// Landing gear part of the F-16: strut and tyre forces of the three wheels
// on the ground under them.
#pragma once

#include <viper/fm/f16_data.hpp>
#include <viper/sim/ground.hpp>
#include <viper/sim/vec.hpp>

#include <array>

namespace viper::fm {

struct GearInput {
    sim::Vec3 position{};     // ECEF, m (the CG)
    sim::Vec3 velocity{};     // relative to the Earth, ECEF axes, m/s
    sim::Quat attitude{};     // body -> ECEF
    sim::Vec3 w_rel{};        // body rates relative to the Earth, body axes, rad/s
    double cg_aft = 0.0;      // m, CG aft of the reference point (MassProperties)
    double steer_deg = 0.0;   // nose wheel, + right
    double brake_left = 0.0;  // 0 .. 1
    double brake_right = 0.0;
};

struct WheelForce {
    bool contact = false;
    sim::Vec3 force{};   // body axes, N
    sim::Vec3 moment{};  // body axes, N m about the CG
};

// Nose, left main, right main, in the order of F16GearData::wheels. The
// caller adds the wheels in this order (the sum order is part of the
// deterministic result).
using GearForces = std::array<WheelForce, 3>;

[[nodiscard]] GearForces gear_forces(const F16GearData& data, const GearInput& in,
                                     const sim::Ground& terrain);

}  // namespace viper::fm
