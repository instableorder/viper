// Terrain level of detail by distance (terrain plan PR 3), kept free of the
// GPU so the rules can be tested on their own.
//
// Each level owns a distance range: level z is drawn out to range(z), and
// every finer level's range is half the one before, so each ring holds
// about the same number of nodes. A node splits into its four children when
// the eye is closer to it than range(z + 1). Across the outer part of a
// level's range (morph_start .. range) its vertices slide onto the parent's
// grid, so when a node meets a coarser neighbour its edge already has the
// neighbour's shape: no cracks, and no pops when a node splits or merges (with
// the mesh densities below, none beyond the error they allow).
//
// That holds when no point of a split node is farther than the start of
// its own morph band: split distance + node diameter <= morph_start(z).
// With the default 30 % band that needs ranges of at least about 260 mesh
// cells; kMinCells keeps a margin (skirts remain as a safety net for
// relief and for nodes still loading).
//
// The mesh: each drawn node takes one of a few grid densities by its relief,
// the coarsest whose vertical error stays under a few pixels. The ordinary
// grid (kGrid) slides as above; a coarser one keeps its posts and blends their
// heights to the parent's, so two surfaces along a shared edge are apart by at
// most their two errors, which the skirts cover. Finer than kGrid is an option
// (TerrainMesh::Fine): over rough ground it would multiply the triangles, so
// only the nearest nodes get it, within a budget.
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
#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

namespace viper::render::terrain_lod {

inline constexpr int kGrid = 64;                      // mesh cells per node side
inline constexpr double kMetresPerDegree = 111320.0;  // of latitude, for sizes only
inline constexpr double kMinCells = 320.0;
inline constexpr double kMorphBand = 0.3;  // share of a level's ring used for the morph

inline constexpr int kSamples = 4 * kGrid;  // height sample intervals per node side

// Mesh densities (cells per node side), coarsest first.
inline constexpr std::array<int, 4> kDensities{16, 32, 64, 128};
inline constexpr std::size_t kDensityCount = kDensities.size();
inline constexpr std::size_t kFixedDensity = 2;  // every node's grid with a fixed mesh: kGrid
static_assert(kDensities[kFixedDensity] == kGrid);
// The grid the vertices are numbered on, the finest: its (kMeshGrid + 1)^2
// posts row by row, then four skirts of kMeshGrid + 1 (north, south, west,
// east). A coarser density uses every 2nd, 4th or 8th of them.
inline constexpr int kMeshGrid = kDensities.back();
inline constexpr int kMeshPosts = kMeshGrid + 1;
static_assert(kMeshPosts * kMeshPosts + 4 * kMeshPosts <= 0x10000);  // 16-bit indices

// Triangles of one node at a density, skirts included.
[[nodiscard]] constexpr std::uint32_t triangles(std::size_t density) noexcept {
    const auto n = static_cast<std::uint32_t>(kDensities[density]);
    return 2 * n * n + 8 * n;
}

// What a view's nodes may draw, in times the fixed mesh's triangles.
inline constexpr double kTriangleBudget = 1.5;
// Keeps the finest grid on as many nodes as the budget allows, in the order
// given (near to far); the others take the next coarser one.
void apply_budget(std::span<std::uint8_t> densities);

struct IndexRange {
    std::uint32_t first = 0;
    std::uint32_t count = 0;
};
// One index list for all densities: cells split north-west to south-east
// like the sim's surface, then the skirts.
struct GridMesh {
    std::vector<std::uint16_t> indices;
    std::array<IndexRange, kDensityCount> ranges{};
};
[[nodiscard]] GridMesh grid_mesh();

// Per density, the largest vertical distance (m) between a node's height
// samples and that grid's triangles, plus the planet's curvature a cell cuts
// off along an edge.
using GridErrors = std::array<float, kDensityCount>;

struct NodeErrors {
    GridErrors own{};
    // Per child (x + 2 y): the error of the child's grids if it takes this
    // node's heights, as it does where it morphs.
    std::array<GridErrors, 4> quadrant{};
};
// From a node's height samples with their one-sample border
// ((kSamples + 3)^2, row by row from the north-west); side_m is the node's size
// on the ground (0: flat earth).
[[nodiscard]] NodeErrors node_errors(std::span<const double> heights, double side_m);

// The larger of two errors per density, for a node between two height sets.
[[nodiscard]] constexpr GridErrors worst(GridErrors a, const GridErrors& b) noexcept {
    for (std::size_t i = 0; i < kDensityCount; ++i) {
        a[i] = std::max(a[i], b[i]);
    }
    return a;
}

// The coarsest density (index into kDensities) whose error is at most
// `allowed` metres, else `finest`.
[[nodiscard]] constexpr std::size_t choose_density(const GridErrors& e, double allowed,
                                                   std::size_t finest = kDensityCount -
                                                                        1) noexcept {
    std::size_t i = 0;
    while (i < finest) {
        if (static_cast<double>(e[i]) <= allowed) {
            break;
        }
        ++i;
    }
    return i;
}

// The error that looks `pixels` pixels high at `distance`.
[[nodiscard]] constexpr double allowed_error(double pixels, double distance,
                                             double pixels_per_tangent) noexcept {
    return pixels * distance / pixels_per_tangent;
}

// A lower bound on the distance from the eye to a node: its bounding sphere,
// or the eye's height above the node's highest point, which is much closer
// to the truth for the nodes underneath.
[[nodiscard]] constexpr double nearest_distance(double to_center, double radius, double eye_height,
                                                double node_top) noexcept {
    return std::max({to_center - radius, eye_height - node_top, 1.0});
}

// Skirt depth per metre of distance: neighbours may be apart by their two
// allowed errors.
[[nodiscard]] constexpr double skirt_per_metre(double pixels, double pixels_per_tangent) noexcept {
    return allowed_error(2.0 * pixels, 1.0, pixels_per_tangent);
}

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
