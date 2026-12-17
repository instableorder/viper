// Mass part of the F-16: mass, centre of gravity and inertia for the fuel
// on board and the external stores.
#pragma once

#include <viper/fm/f16_data.hpp>
#include <viper/fm/f16_stores.hpp>

namespace viper::fm {

struct MassProperties {
    double m = 0.0;                                     // kg
    double ixx = 0.0, iyy = 0.0, izz = 0.0, ixz = 0.0;  // kg m^2
    double xcg = 0.35;                                  // fraction of mac
    double cg_aft = 0.0;    // m, CG aft of the aerodynamic reference point
    double cg_right = 0.0;  // m, CG right of the plane of symmetry (uneven stores)
};

// fuel in kg (internal). The inertias of the clean airplane are those of
// the TP-1538 airplane scaled with mass (estimated); its CG moves linearly
// with the fuel fraction.
[[nodiscard]] MassProperties mass_properties(const F16MassData& data, const F16Geometry& geometry,
                                             double fuel) noexcept;
// The same with stores: each store and its fuel is a mass at its station
// (a slender body along x for its own inertia). The products of inertia
// with y of an uneven load are left out.
[[nodiscard]] MassProperties mass_properties(const F16MassData& data, const F16Geometry& geometry,
                                             double fuel, const F16StoresData& stores,
                                             const StoresState& loaded) noexcept;

}  // namespace viper::fm
