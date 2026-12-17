#include <viper/fm/f16_mass.hpp>

#include <algorithm>
#include <array>
#include <cstddef>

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

MassProperties mass_properties(const F16MassData& data, const F16Geometry& geometry, double fuel,
                               const F16StoresData& stores, const StoresState& loaded) noexcept {
    const MassProperties clean = mass_properties(data, geometry, fuel);
    // Position of each mass from the reference point, body axes.
    double m = clean.m;
    double mx = clean.m * -clean.cg_aft, my = 0.0, mz = 0.0;
    std::array<double, kStations> sm{};
    bool any = false;
    for (std::size_t i = 0; i < kStations; ++i) {
        if (loaded.store[i] == Store::kNone) {
            continue;
        }
        any = true;
        sm[i] = stores[loaded.store[i]].mass + loaded.fuel[i];
        m += sm[i];
        mx += sm[i] * stores.station[i].x;
        my += sm[i] * stores.station[i].y;
        mz += sm[i] * stores.station[i].z;
    }
    if (!any) {
        return clean;  // bit for bit the clean airplane
    }
    MassProperties out = clean;
    out.m = m;
    const double cx = mx / m, cy = my / m, cz = mz / m;
    out.cg_aft = -cx;
    out.cg_right = cy;
    out.xcg = geometry.xcg_ref + out.cg_aft / geometry.mac;
    // Parallel axes: the clean airplane and every store about the new CG.
    const auto add = [&](double mass, double x, double y, double z) {
        const double rx = x - cx, ry = y - cy, rz = z - cz;
        out.ixx += mass * (ry * ry + rz * rz);
        out.iyy += mass * (rx * rx + rz * rz);
        out.izz += mass * (rx * rx + ry * ry);
        out.ixz += mass * rx * rz;
    };
    add(clean.m, -clean.cg_aft, 0.0, 0.0);
    for (std::size_t i = 0; i < kStations; ++i) {
        if (loaded.store[i] == Store::kNone) {
            continue;
        }
        add(sm[i], stores.station[i].x, stores.station[i].y, stores.station[i].z);
        // The store itself: a slender body along x.
        const double len = stores[loaded.store[i]].length;
        const double own = sm[i] * len * len / 12.0;
        out.iyy += own;
        out.izz += own;
    }
    return out;
}

}  // namespace viper::fm
