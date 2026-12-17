// Terrain level of detail (terrain plan PR 3): the node frame's accuracy and
// the rule that keeps neighbouring nodes crack-free (terrain_lod.hpp).
#include "test_harness.hpp"

#include <viper/render/terrain_lod.hpp>
#include <viper/sim/geo.hpp>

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

}  // namespace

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
