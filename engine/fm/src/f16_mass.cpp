#include <viper/fm/f16_mass.hpp>

#include <algorithm>

namespace viper::fm {

MassProperties mass_properties(const F16MassData& data, const F16Geometry& geometry,
                               double fuel) noexcept {
    MassProperties m{};
    m.m = data.empty_mass + fuel;
    // Inertia scaled with mass from the TP-1538 airplane (estimated).
    const double k = m.m / data.ref_mass;
    m.ixx = data.ixx * k;
    m.iyy = data.iyy * k;
    m.izz = data.izz * k;
    m.ixz = data.ixz * k;
    const double f = data.fuel_max > 0.0 ? std::clamp(fuel / data.fuel_max, 0.0, 1.0) : 0.0;
    m.xcg = data.cg_empty + (data.cg_full - data.cg_empty) * f;
    m.cg_aft = (m.xcg - geometry.xcg_ref) * geometry.mac;
    return m;
}

}  // namespace viper::fm
