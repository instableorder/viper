#include <viper/render/terrain_lod.hpp>
#include <viper/sim/geo.hpp>

#include <algorithm>
#include <cmath>

namespace viper::render::terrain_lod {

namespace {

[[nodiscard]] sim::Vec3 geodetic_up(double lat_deg, double lon_deg) {
    const double la = lat_deg * (3.14159265358979323846 / 180.0);
    const double lo = lon_deg * (3.14159265358979323846 / 180.0);
    return {std::cos(la) * std::cos(lo), std::cos(la) * std::sin(lo), std::sin(la)};
}

// Height of a grid cell's two triangles at (fx, fy) in the cell, the split
// running from the north-west corner to the south-east one.
[[nodiscard]] double on_cell(double nw, double ne, double sw, double se, double fx, double fy) {
    return fy >= fx ? nw + fy * (sw - nw) + fx * (se - sw) : nw + fx * (ne - nw) + fy * (se - ne);
}

// The largest height error of a grid over a node, per quarter of the node
// (x + 2 y). `inner` is the first sample past the border.
[[nodiscard]] std::array<double, 4> grid_error(const double* inner, std::size_t row, int cells) {
    const int stride = kSamples / cells;
    const int half = cells / 2;
    const double step = 1.0 / stride;
    const auto at = [&](int x, int y) {
        return inner[static_cast<std::size_t>(y) * row + static_cast<std::size_t>(x)];
    };
    // Two cells agree along the edge they share, so each cell leaves its last
    // row and column to the next one, up to the quarter's edge.
    const auto samples_of = [&](int cell) { return stride + ((cell + 1) % half == 0 ? 1 : 0); };
    std::array<double, 4> worst{};
    for (int cy = 0; cy < cells; ++cy) {
        for (int cx = 0; cx < cells; ++cx) {
            const int x0 = cx * stride;
            const int y0 = cy * stride;
            const double nw = at(x0, y0);
            const double ne = at(x0 + stride, y0);
            const double sw = at(x0, y0 + stride);
            const double se = at(x0 + stride, y0 + stride);
            const auto east = static_cast<std::size_t>(cx / half);
            const auto south = static_cast<std::size_t>(cy / half);
            double& w = worst[east + 2 * south];
            for (int y = 0; y < samples_of(cy); ++y) {
                for (int x = 0; x < samples_of(cx); ++x) {
                    const double m = on_cell(nw, ne, sw, se, x * step, y * step);
                    w = std::max(w, std::abs(at(x0 + x, y0 + y) - m));
                }
            }
        }
    }
    return worst;
}

constexpr double kEarthRadius = 6.371e6;

}  // namespace

void apply_budget(std::span<std::uint8_t> densities) {
    constexpr std::size_t kFinest = kDensityCount - 1;
    std::uint64_t total = 0;
    for (const std::uint8_t d : densities) {
        total += triangles(std::min<std::size_t>(d, kFinest - 1));
    }
    const double budget = kTriangleBudget * static_cast<double>(triangles(kFixedDensity)) *
                          static_cast<double>(densities.size());
    constexpr std::uint32_t kExtra = triangles(kFinest) - triangles(kFinest - 1);
    for (std::uint8_t& d : densities) {
        if (d != kFinest) {
            continue;
        }
        if (static_cast<double>(total + kExtra) <= budget) {
            total += kExtra;
        } else {
            d = static_cast<std::uint8_t>(kFinest - 1);
        }
    }
}

GridMesh grid_mesh() {
    GridMesh mesh;
    std::vector<std::uint16_t>& idx = mesh.indices;
    const auto post = [](int i, int j) { return static_cast<std::uint16_t>(j * kMeshPosts + i); };
    for (std::size_t d = 0; d < kDensityCount; ++d) {
        const int step = kMeshGrid / kDensities[d];
        mesh.ranges[d].first = static_cast<std::uint32_t>(idx.size());
        for (int j = 0; j < kMeshGrid; j += step) {
            for (int i = 0; i < kMeshGrid; i += step) {
                const std::uint16_t a = post(i, j);                // NW
                const std::uint16_t b = post(i + step, j);         // NE
                const std::uint16_t c = post(i, j + step);         // SW
                const std::uint16_t e = post(i + step, j + step);  // SE
                idx.insert(idx.end(), {a, c, e, a, e, b});
            }
        }
        for (int side = 0; side < 4; ++side) {
            for (int s = 0; s < kMeshGrid; s += step) {
                const auto edge = [&](int t) {
                    const int i = side < 2 ? t : (side == 2 ? 0 : kMeshGrid);
                    const int j = side < 2 ? (side == 0 ? 0 : kMeshGrid) : t;
                    return post(i, j);
                };
                const auto skirt = [&](int t) {
                    return static_cast<std::uint16_t>(kMeshPosts * kMeshPosts + side * kMeshPosts +
                                                      t);
                };
                idx.insert(idx.end(), {edge(s), edge(s + step), skirt(s + step), edge(s),
                                       skirt(s + step), skirt(s)});
            }
        }
        mesh.ranges[d].count = static_cast<std::uint32_t>(idx.size()) - mesh.ranges[d].first;
    }
    return mesh;
}

NodeErrors node_errors(std::span<const double> heights, double side_m) {
    constexpr std::size_t kRow = kSamples + 3;
    const double* inner = heights.data() + kRow + 1;
    const auto with_curvature = [&](double error, int cells) {
        const double cell = side_m / cells;
        return static_cast<float>(error + cell * cell / (8.0 * kEarthRadius));
    };
    NodeErrors out;
    for (std::size_t d = 0; d < kDensityCount; ++d) {
        const std::array<double, 4> e = grid_error(inner, kRow, kDensities[d]);
        out.own[d] = with_curvature(*std::max_element(e.begin(), e.end()), kDensities[d]);
        for (std::size_t q = 0; q < 4 && d > 0; ++q) {
            // A child's grid over this node's heights is the next finer grid here.
            out.quadrant[q][d - 1] = with_curvature(e[q], kDensities[d]);
        }
    }
    for (GridErrors& q : out.quadrant) {
        q.back() = with_curvature(0.0, kSamples);  // a post on every sample
    }
    return out;
}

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
