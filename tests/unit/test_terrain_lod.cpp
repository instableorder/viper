// Terrain level of detail (terrain plan PR 3): the node frame's accuracy and
// the rule that keeps neighbouring nodes crack-free (terrain_lod.hpp).
#include "test_harness.hpp"

#include <viper/render/terrain_lod.hpp>
#include <viper/sim/geo.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <map>
#include <vector>

using namespace viper;
namespace lod = render::terrain_lod;
using terrain::TileKey;

namespace {

sim::Vec3 ecef(double lat, double lon, double h) {
    return sim::geo::to_ecef({sim::degrees(lat), sim::degrees(lon), sim::metres(h)});
}

// A tile under a point at level z.
TileKey key_at(std::uint32_t z, double lat, double lon) {
    const double span = terrain::span_deg(static_cast<int>(z));
    return {z, static_cast<std::uint32_t>(std::floor((lon + 180.0) / span)),
            static_cast<std::uint32_t>(std::floor((90.0 - lat) / span))};
}

// Bounding sphere of a node on the ellipsoid (height 0), as build_node()
// computes it.
void sphere(const TileKey& k, sim::Vec3& c, double& r) {
    const lod::NodeFrame f = lod::node_frame(k, 0.0);
    sim::Vec3 lo = f.points[0];
    sim::Vec3 hi = lo;
    for (int j = 0; j <= 4; ++j) {
        for (int i = 0; i <= 4; ++i) {
            const sim::Vec3 p = lod::evaluate(f, i / 4.0, j / 4.0, 0.0);
            lo = {std::min(lo.x, p.x), std::min(lo.y, p.y), std::min(lo.z, p.z)};
            hi = {std::max(hi.x, p.x), std::max(hi.y, p.y), std::max(hi.z, p.z)};
        }
    }
    const double quarter = terrain::span_deg(static_cast<int>(k.z)) * lod::kMetresPerDegree / 4.0;
    c = f.origin + (lo + hi) * 0.5;
    r = sim::norm(hi - lo) * 0.5 + quarter * quarter / (8.0 * 6.3e6);
}

// The selection of TerrainRenderer::select() without streaming or culling.
void select(const TileKey& k, const lod::Ranges& ranges, const sim::Vec3& eye,
            std::uint32_t max_level, std::map<TileKey, int>& leaves) {
    sim::Vec3 c;
    double r = 0.0;
    sphere(k, c, r);
    const double dist = std::max(sim::norm(c - eye) - r, 0.0);
    if (k.z < max_level && dist < ranges.split_distance(k.z)) {
        for (std::uint32_t dy = 0; dy < 2; ++dy) {
            for (std::uint32_t dx = 0; dx < 2; ++dx) {
                select({k.z + 1, k.x * 2 + dx, k.y * 2 + dy}, ranges, eye, max_level, leaves);
            }
        }
        return;
    }
    leaves[k] = 0;
}

const TileKey* leaf_at(const std::map<TileKey, int>& leaves, double lat, double lon) {
    for (std::uint32_t z = 0; z <= 22; ++z) {
        const auto it = leaves.find(key_at(z, lat, lon));
        if (it != leaves.end()) {
            return &it->first;
        }
    }
    return nullptr;
}

// A node's height samples with their border, from a height per sample
// coordinate (0 .. lod::kSamples across the node).
template <class F>
std::vector<double> samples(F height) {
    constexpr int kRow = lod::kSamples + 3;
    std::vector<double> h;
    h.reserve(std::size_t{kRow} * kRow);
    for (int y = 0; y < kRow; ++y) {
        for (int x = 0; x < kRow; ++x) {
            h.push_back(height(x - 1, y - 1));
        }
    }
    return h;
}

// Rough ground with features of many sizes, per sample coordinate.
double rough(double x, double y) {
    return 40.0 * std::sin(x * 0.031 + y * 0.012) + 9.0 * std::sin(x * 0.17 - y * 0.23) +
           2.5 * std::sin(x * 0.71) * std::sin(y * 0.53) + 0.6 * std::sin((x + 2 * y) * 1.9);
}

// Height of a `cells` grid's edge at sample coordinate t along it, the edge's
// posts taking the heights of `post`.
template <class F>
double edge_height(int cells, int samples_per_side, int t, F post) {
    const int stride = samples_per_side / cells;
    const int t0 = std::min(t / stride, cells - 1) * stride;
    const double f = static_cast<double>(t - t0) / stride;
    return post(t0) * (1.0 - f) + post(t0 + stride) * f;
}

}  // namespace

VIPER_TEST("terrain lod: grid errors of a plane, a ridge and a diagonal") {
    const lod::GridErrors plane =
        lod::node_errors(samples([](int x, int y) { return 100.0 + 0.5 * x - 0.25 * y; }), 0.0).own;
    for (const float e : plane) {
        CHECK(e < 1e-4F);
    }
    // A ridge along sample column 4, 30 m high and one sample wide: on a post
    // of the two finest grids only.
    const lod::GridErrors ridge =
        lod::node_errors(samples([](int x, int) { return x == 4 ? 30.0 : 0.0; }), 0.0).own;
    CHECK(ridge[0] == 30.0F);
    CHECK(ridge[1] == 30.0F);
    // On the 64 grid the sides of the ridge's triangles are 4 samples wide.
    CHECK(std::abs(ridge[2] - 22.5F) < 1e-4F);
    CHECK(std::abs(ridge[3] - 15.0F) < 1e-4F);
    // A crease along the cells' split is kept, one across it is not.
    const auto crease = [](int sign) {
        return lod::node_errors(samples([sign](int x, int y) {
                                    const int across = ((x - sign * y) % 32 + 32) % 32;
                                    return static_cast<double>(std::abs(across - 16));
                                }),
                                0.0)
            .own[0];
    };
    CHECK(crease(1) < 1e-4F);
    CHECK(crease(-1) == 16.0F);
    // The curvature a cell cuts off.
    const lod::GridErrors flat =
        lod::node_errors(samples([](int, int) { return 0.0; }), 100000.0).own;
    for (std::size_t d = 0; d < lod::kDensityCount; ++d) {
        const double cell = 100000.0 / lod::kDensities[d];
        CHECK(std::abs(static_cast<double>(flat[d]) - cell * cell / (8.0 * 6.371e6)) < 1e-4);
    }
}

VIPER_TEST("terrain lod: a quarter's errors are those of the quarter as a node of its own") {
    constexpr int S = lod::kSamples;
    const auto ground = [](int x, int y) { return rough(x, y); };
    const lod::NodeErrors node = lod::node_errors(samples(ground), 2000.0);
    for (int q = 0; q < 4; ++q) {
        for (std::size_t d = 0; d + 1 < lod::kDensityCount; ++d) {
            // Every sample of the quarter, its edges included, against the triangles.
            const int stride = S / 2 / lod::kDensities[d];
            double worst = 0.0;
            for (int y = 0; y <= S / 2; ++y) {
                for (int x = 0; x <= S / 2; ++x) {
                    const int gx = x + (q & 1) * S / 2;
                    const int gy = y + (q >> 1) * S / 2;
                    const int x0 = std::min(x / stride, lod::kDensities[d] - 1) * stride + gx - x;
                    const int y0 = std::min(y / stride, lod::kDensities[d] - 1) * stride + gy - y;
                    const double fx = static_cast<double>(gx - x0) / stride;
                    const double fy = static_cast<double>(gy - y0) / stride;
                    const double nw = ground(x0, y0);
                    const double se = ground(x0 + stride, y0 + stride);
                    const double other =
                        fy >= fx ? ground(x0, y0 + stride) : ground(x0 + stride, y0);
                    const double low = std::min(fx, fy);
                    const double high = std::max(fx, fy);
                    const double on = nw * (1.0 - high) + other * (high - low) + se * low;
                    worst = std::max(worst, std::abs(ground(gx, gy) - on));
                }
            }
            const double cell = 1000.0 / lod::kDensities[d];
            worst += cell * cell / (8.0 * 6.371e6);
            CHECK(std::abs(static_cast<double>(node.quadrant[static_cast<std::size_t>(q)][d]) -
                           worst) < 1e-4);
        }
    }
}

VIPER_TEST("terrain lod: a coarser grid is never better, the choice is monotonic") {
    const lod::NodeErrors e =
        lod::node_errors(samples([](int x, int y) { return rough(x, y); }), 1200.0);
    for (std::size_t d = 0; d + 1 < lod::kDensityCount; ++d) {
        CHECK(e.own[d] >= e.own[d + 1]);
        for (const lod::GridErrors& q : e.quadrant) {
            CHECK(q[d] >= q[d + 1]);
        }
    }
    std::size_t at_distance = lod::kDensityCount - 1;
    for (int step = 0; step < 53; ++step) {
        const double dist = std::pow(1.3, step);  // to 840 km
        const std::size_t c = lod::choose_density(e.own, lod::allowed_error(1.0, dist, 1000.0));
        CHECK(c <= at_distance);
        at_distance = c;
    }
    CHECK(at_distance == 0);
    CHECK(lod::choose_density(e.own, 0.0, lod::kFixedDensity) == lod::kFixedDensity);
    std::size_t at_pixels = lod::kDensityCount - 1;
    for (int step = 0; step < 21; ++step) {
        const double px = 0.25 * std::pow(1.5, step);  // to 830
        const std::size_t c = lod::choose_density(e.own, lod::allowed_error(px, 2000.0, 1000.0));
        CHECK(c <= at_pixels);
        at_pixels = c;
    }
    // Under the eye the sphere says nothing; the height above the node does.
    CHECK(lod::nearest_distance(500.0, 700.0, 3000.0, 1000.0) == 2000.0);
    CHECK(lod::nearest_distance(500.0, 700.0, 900.0, 1000.0) == 1.0);
    // Skirts reach at least as far down as two allowed errors.
    CHECK(lod::skirt_per_metre(1.0, 1000.0) * 5000.0 >=
          2.0 * lod::allowed_error(1.0, 5000.0, 1000.0));
}

VIPER_TEST("terrain lod: every grid covers the tile once, one way round") {
    const lod::GridMesh mesh = lod::grid_mesh();
    constexpr int kPosts = lod::kMeshPosts;
    constexpr int kSurface = kPosts * kPosts;
    std::uint32_t next = 0;
    for (std::size_t d = 0; d < lod::kDensityCount; ++d) {
        const lod::IndexRange r = mesh.ranges[d];
        const int cells = lod::kDensities[d];
        CHECK(r.first == next);
        CHECK(r.count == 3 * lod::triangles(d));
        next += r.count;
        std::map<std::pair<int, int>, int> edges;  // directed edges of the surface
        long long area = 0;                        // twice, in mesh posts
        int bad_index = 0;
        int bad_winding = 0;
        int skirts = 0;
        for (std::uint32_t t = r.first; t < r.first + r.count; t += 3) {
            const int v[3] = {mesh.indices[t], mesh.indices[t + 1], mesh.indices[t + 2]};
            if (v[0] >= kSurface || v[1] >= kSurface || v[2] >= kSurface) {
                ++skirts;
                for (const int i : v) {
                    bad_index += i >= kSurface + 4 * kPosts ? 1 : 0;
                }
                continue;
            }
            const auto x = [&](int i) { return v[i] % kPosts; };
            const auto y = [&](int i) { return v[i] / kPosts; };
            const int twice = (x(1) - x(0)) * (y(2) - y(0)) - (x(2) - x(0)) * (y(1) - y(0));
            bad_winding += twice >= 0 ? 1 : 0;
            area -= twice;
            for (int i = 0; i < 3; ++i) {
                ++edges[{v[i], v[(i + 1) % 3]}];
            }
        }
        CHECK(bad_index == 0);
        CHECK(bad_winding == 0);
        CHECK(skirts == 8 * cells);
        CHECK(area == 2LL * lod::kMeshGrid * lod::kMeshGrid);
        // No edge twice the same way, and unmatched only along the border.
        int overlaps = 0;
        int border = 0;
        for (const auto& [e, count] : edges) {
            overlaps += count > 1 ? 1 : 0;
            border += edges.contains({e.second, e.first}) ? 0 : 1;
        }
        CHECK(overlaps == 0);
        CHECK(border == 4 * cells);
    }
    CHECK(next == mesh.indices.size());
}

VIPER_TEST("terrain lod: the finest grid goes to the nearest nodes within the budget") {
    constexpr auto kFinest = static_cast<std::uint8_t>(lod::kDensityCount - 1);
    const auto total = [](const std::vector<std::uint8_t>& d) {
        double n = 0.0;
        for (const std::uint8_t i : d) {
            n += lod::triangles(i);
        }
        return n;
    };
    const double fixed = 100.0 * lod::triangles(lod::kFixedDensity);
    std::vector<std::uint8_t> rough_ground(100, kFinest);
    lod::apply_budget(rough_ground);
    const auto first_coarser = std::find(rough_ground.begin(), rough_ground.end(), kFinest - 1);
    CHECK(first_coarser != rough_ground.begin());
    CHECK(std::all_of(first_coarser, rough_ground.end(),
                      [](std::uint8_t d) { return d == kFinest - 1; }));
    CHECK(total(rough_ground) <= lod::kTriangleBudget * fixed);
    CHECK(total(rough_ground) > (lod::kTriangleBudget - 0.05) * fixed);
    // Within the budget nothing changes.
    std::vector<std::uint8_t> flat(100, 0);
    flat.back() = kFinest;
    lod::apply_budget(flat);
    CHECK(flat.back() == kFinest);
    CHECK(flat.front() == 0);
}

VIPER_TEST("terrain lod: shared edges stay within the two errors") {
    constexpr int S = lod::kSamples;
    // Two nodes of one level side by side, west and east.
    const auto west = [](int x, int y) { return rough(x, y); };
    const auto east = [](int x, int y) { return rough(x + S, y); };
    const lod::NodeErrors w = lod::node_errors(samples(west), 0.0);
    const lod::NodeErrors e = lod::node_errors(samples(east), 0.0);
    int apart = 0;
    for (std::size_t a = 0; a < lod::kDensityCount; ++a) {
        for (std::size_t b = 0; b < lod::kDensityCount; ++b) {
            for (int t = 0; t <= S; ++t) {
                const double l =
                    edge_height(lod::kDensities[a], S, t, [&](int y) { return west(S, y); });
                const double r =
                    edge_height(lod::kDensities[b], S, t, [&](int y) { return east(0, y); });
                apart += std::abs(l - r) > static_cast<double>(w.own[a] + e.own[b]) + 1e-4 ? 1 : 0;
            }
        }
    }
    CHECK(apart == 0);
    // A node's western half-size neighbour, at the end of its morph band: the
    // coarse node's heights at every second sample, the fine node's posts
    // blended all the way to them.
    const auto coarse = [](int x, int y) { return rough(2 * x, 2 * y); };
    const lod::NodeErrors c = lod::node_errors(samples(coarse), 0.0);
    // The fine node is the north-east child of the node west of `coarse`, so
    // its east edge is the northern half of the coarse west edge.
    const lod::NodeErrors parent =
        lod::node_errors(samples([&](int x, int y) { return coarse(x - S, y); }), 0.0);
    apart = 0;
    for (std::size_t a = 0; a < lod::kDensityCount; ++a) {
        for (std::size_t b = 0; b < lod::kDensityCount; ++b) {
            for (int t = 0; t <= S / 2; ++t) {  // parent samples
                const double fine =
                    edge_height(lod::kDensities[a], S / 2, t, [&](int y) { return coarse(0, y); });
                const double other =
                    edge_height(lod::kDensities[b], S, t, [&](int y) { return coarse(0, y); });
                apart += std::abs(fine - other) >
                                 static_cast<double>(parent.quadrant[1][a] + c.own[b]) + 1e-4
                             ? 1
                             : 0;
            }
        }
    }
    CHECK(apart == 0);
}

VIPER_TEST("terrain lod: node frame within 2 cm of the ellipsoid from level 9") {
    for (std::uint32_t z = 7; z <= 18; ++z) {
        const TileKey k = key_at(z, 36.27, -115.62);
        const lod::NodeFrame f = lod::node_frame(k, 1500.0);
        const double span = terrain::span_deg(static_cast<int>(z));
        const double west = -180.0 + k.x * span;
        const double north = 90.0 - k.y * span;
        double worst = 0.0;
        for (int j = 0; j <= 16; ++j) {
            for (int i = 0; i <= 16; ++i) {
                const double u = i / 16.0;
                const double v = j / 16.0;
                const sim::Vec3 exact = ecef(north - v * span, west + u * span, 3000.0);
                const sim::Vec3 got = f.origin + lod::evaluate(f, u, v, 3000.0);
                worst = std::max(worst, sim::norm(exact - got));
            }
        }
        CHECK(worst < (z >= 9 ? 0.02 : (z == 8 ? 0.2 : 1.5)));
    }
}

VIPER_TEST("terrain lod: a split node lies inside its neighbours' unmorphed band") {
    // The crack-free rule: points of a split node are no farther than the
    // split distance plus the node's diameter, which must stay short of the
    // morph band of a same-level neighbour.
    const lod::Ranges r = lod::Ranges::from_view(100.0, 3.0, 6);  // the minimum range
    CHECK(r.cells == lod::kMinCells);
    for (std::uint32_t z = 8; z <= 20; ++z) {
        const double diameter = std::sqrt(2.0) * lod::cell_m(z) * lod::kGrid;
        CHECK(r.split_distance(z) + diameter < r.morph_start(z));
        CHECK(r.morph(z, r.morph_start(z)) == 0.0);
        CHECK(r.morph(z, r.range(z)) == 1.0);
        CHECK(r.range(z + 1) == 0.5 * r.range(z));
    }
    CHECK(r.morph(6, 1e9) == 0.0);  // roots never morph
}

VIPER_TEST("terrain lod: neighbours differ by one level and meet on the coarser grid") {
    // Eyes low over the Spring Mountains and higher up; every shared edge
    // post must be fully morphed on the finer side and unmorphed on the
    // coarser side.
    const lod::Ranges ranges = lod::Ranges::from_view(1074.0, 3.0, 7);
    const TileKey root = key_at(7, 36.27, -115.62);
    struct Eye {
        double lat, lon, h;
    };
    const Eye eyes[] = {{36.27, -115.62, 30.0},
                        {36.30, -115.60, 600.0},
                        {36.24, -115.66, 3000.0},
                        {36.28, -115.63, 12000.0}};
    for (const Eye& e : eyes) {
        const sim::Vec3 eye = ecef(e.lat, e.lon, e.h);
        std::map<TileKey, int> leaves;
        select(root, ranges, eye, 18, leaves);
        CHECK(leaves.size() > 50);
        std::uint32_t deepest = 0;
        int bad_level = 0;
        int bad_morph = 0;
        for (const auto& [k, unused] : leaves) {
            deepest = std::max(deepest, k.z);
            const double span = terrain::span_deg(static_cast<int>(k.z));
            const double west = -180.0 + k.x * span;
            const double north = 90.0 - k.y * span;
            const double eps = span * 1e-6;
            for (int s = 0; s <= lod::kGrid; ++s) {
                const double t = s * span / lod::kGrid;
                // North, south, west, east edges and a point just outside.
                const std::array<std::array<double, 4>, 4> edges{{
                    {north, west + t, north + eps, west + t},
                    {north - span, west + t, north - span - eps, west + t},
                    {north - t, west, north - t, west - eps},
                    {north - t, west + span, north - t, west + span + eps},
                }};
                for (const auto& ed : edges) {
                    const TileKey* n = leaf_at(leaves, ed[2], ed[3]);
                    if (n == nullptr || n->z >= k.z) {
                        continue;  // outside the root, or the same or a finer level
                    }
                    if (k.z - n->z > 1) {
                        ++bad_level;
                        continue;
                    }
                    const double d = sim::norm(ecef(ed[0], ed[1], 0.0) - eye);
                    if (ranges.morph(k.z, d) < 1.0) {
                        ++bad_morph;
                    }
                    if (ranges.morph(n->z, d) > 0.0) {
                        ++bad_morph;
                    }
                }
            }
        }
        CHECK(bad_level == 0);
        CHECK(bad_morph == 0);
        CHECK(deepest >= (e.h < 100.0 ? 17U : 9U));
    }
}
