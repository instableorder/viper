// Mass part of the F-16: mass, centre of gravity and inertia for the fuel
// on board.
#pragma once

#include <viper/fm/f16_data.hpp>

namespace viper::fm {

struct MassProperties {
    double m = 0.0;                                     // kg
    double ixx = 0.0, iyy = 0.0, izz = 0.0, ixz = 0.0;  // kg m^2
    double xcg = 0.35;                                  // fraction of mac
    double cg_aft = 0.0;  // m, CG aft of the aerodynamic reference point
};

// fuel in kg. The inertias are those of the TP-1538 airplane scaled with
// mass (estimated); the CG moves linearly with the fuel fraction.
[[nodiscard]] MassProperties mass_properties(const F16MassData& data, const F16Geometry& geometry,
                                             double fuel) noexcept;

}  // namespace viper::fm
