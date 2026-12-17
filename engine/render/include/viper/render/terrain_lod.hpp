// Terrain level of detail by distance (terrain plan PR 3), kept free of the
// GPU so the rules can be tested on their own.
//
// Each level owns a distance range: level z is drawn out to range(z), and
// every finer level's range is half the one before, so each ring holds
// about the same number of nodes. A node splits into its four children when
// the eye is closer to it than range(z + 1). Across the outer part of a
// level's range (morph_start .. range) its vertices slide onto the parent's
// grid, so when a node meets a coarser neighbour its edge already has the
// neighbour's shape: no cracks, and no pops when a node splits or merges.
//
// That holds when no point of a split node is farther than the start of
// its own morph band: split distance + node diameter <= morph_start(z).
// With the default 30 % band that needs ranges of at least about 260 mesh
// cells; kMinCells keeps a margin (skirts remain as a safety net for
// relief and for nodes still loading).
//
// The node frame: a node's ellipsoid surface as a biquadratic patch
// through nine points, evaluated on the GPU. Its error is under 1 m for a
// level-7 node (156 km) and under 2 cm from level 9 down; level 6 nodes
// (about 8 m) are only drawn hundreds of km away.
#pragma once

#include <viper/render/math.hpp>
#include <viper/sim/vec.hpp>
#include <viper/terrain/tile.hpp>

#include <algorithm>
#include <array>

namespace viper::render::terrain_lod {

inline constexpr int kGrid = 64;                      // mesh cells per node side
inline constexpr double kMetresPerDegree = 111320.0;  // of latitude, for sizes only
inline constexpr double kMinCells = 320.0;
inline constexpr double kMorphBand = 0.3;  // share of a level's ring used for the morph

// Mesh cell size of a level, metres (north-south).
[[nodiscard]] constexpr double cell_m(std::uint32_t z) noexcept {
    return terrain::span_deg(static_cast<int>(z)) * kMetresPerDegree / kGrid;
}

struct Ranges {
    double cells = kMinCells;  // range of a level, in its own mesh cells
    std::uint32_t root_level = 0;

    // From the screen: a mesh cell may span `pixels` pixels at most (at the
    // view's centre), for a view with this many pixels per unit tangent.
    static Ranges from_view(double pixels_per_tangent, double pixels, std::uint32_t root_level) {
        Ranges r;
        r.cells = std::max(pixels_per_tangent / std::max(pixels, 0.5), kMinCells);
        r.root_level = root_level;
        return r;
    }
    // Farthest distance level z is drawn at (roots: everywhere).
    [[nodiscard]] double range(std::uint32_t z) const noexcept {
        return z <= root_level ? 1e300 : cells * cell_m(z);
    }
    // A level-z node splits when the eye is closer than this.
    [[nodiscard]] double split_distance(std::uint32_t z) const noexcept { return range(z + 1); }
    [[nodiscard]] double morph_start(std::uint32_t z) const noexcept {
        return z <= root_level ? 1e300 : range(z) - kMorphBand * (range(z) - range(z + 1));
    }
    [[nodiscard]] double morph_end(std::uint32_t z) const noexcept { return range(z); }
    // Morph factor of a point at distance d in a level-z node: 0 own grid,
    // 1 the parent's.
    [[nodiscard]] double morph(std::uint32_t z, double d) const noexcept {
        if (z <= root_level) {
            return 0.0;
        }
        const double s = morph_start(z);
        const double e = morph_end(z);
        return std::clamp((d - s) / (e - s), 0.0, 1.0);
    }
};

// The node frame: ellipsoid points and geodetic up at (u, v) = (i / 2,
// j / 2), index 3 j + i, relative to `origin`.
struct NodeFrame {
    sim::Vec3 origin{};
    std::array<sim::Vec3, 9> points{};
    std::array<sim::Vec3, 9> ups{};
};

// The frame of a tile, origin on the ellipsoid normal through the tile's
// centre at height origin_height.
[[nodiscard]] NodeFrame node_frame(const terrain::TileKey& k, double origin_height);

// Quadratic Lagrange weights at 0, 1/2, 1, and their derivatives.
[[nodiscard]] constexpr std::array<double, 3> quad_weights(double t) noexcept {
    return {2.0 * (t - 0.5) * (t - 1.0), -4.0 * t * (t - 1.0), 2.0 * t * (t - 0.5)};
}

// Point at (u, v) and height h above the ellipsoid, relative to the
// frame's origin, as the vertex shader computes it (in double here).
[[nodiscard]] sim::Vec3 evaluate(const NodeFrame& f, double u, double v, double h);

}  // namespace viper::render::terrain_lod
