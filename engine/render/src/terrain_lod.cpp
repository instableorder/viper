#include <viper/render/terrain_lod.hpp>
#include <viper/sim/geo.hpp>

#include <cmath>

namespace viper::render::terrain_lod {

namespace {

[[nodiscard]] sim::Vec3 geodetic_up(double lat_deg, double lon_deg) {
    const double la = lat_deg * (3.14159265358979323846 / 180.0);
    const double lo = lon_deg * (3.14159265358979323846 / 180.0);
    return {std::cos(la) * std::cos(lo), std::cos(la) * std::sin(lo), std::sin(la)};
}

}  // namespace

NodeFrame node_frame(const terrain::TileKey& k, double origin_height) {
    const double span = terrain::span_deg(static_cast<int>(k.z));
    const double west = -180.0 + k.x * span;
    const double north = 90.0 - k.y * span;
    NodeFrame f;
    const double clat = north - 0.5 * span;
    const double clon = west + 0.5 * span;
    f.origin =
        sim::geo::to_ecef({sim::degrees(clat), sim::degrees(clon), sim::metres(origin_height)});
    for (int j = 0; j < 3; ++j) {
        for (int i = 0; i < 3; ++i) {
            const double lat = north - j * 0.5 * span;
            const double lon = west + i * 0.5 * span;
            const std::size_t c = (3 * static_cast<std::size_t>(j)) + static_cast<std::size_t>(i);
            f.points[c] =
                sim::geo::to_ecef({sim::degrees(lat), sim::degrees(lon), sim::metres(0.0)}) -
                f.origin;
            f.ups[c] = geodetic_up(lat, lon);
        }
    }
    return f;
}

sim::Vec3 evaluate(const NodeFrame& f, double u, double v, double h) {
    const std::array<double, 3> wu = quad_weights(u);
    const std::array<double, 3> wv = quad_weights(v);
    sim::Vec3 p{};
    sim::Vec3 n{};
    for (std::size_t j = 0; j < 3; ++j) {
        for (std::size_t i = 0; i < 3; ++i) {
            const double w = wu[i] * wv[j];
            p = p + f.points[3 * j + i] * w;
            n = n + f.ups[3 * j + i] * w;
        }
    }
    return p + sim::normalized(n) * h;
}

}  // namespace viper::render::terrain_lod
