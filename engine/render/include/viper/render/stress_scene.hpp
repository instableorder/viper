// The stress scene file (visual-fidelity slice, PR 1; DR-56): one binary
// file with the buildings, the road and waterway ribbons and the tree scatter
// of a scene box, as tools/stress/extract_osm.py writes it from an OpenStreetMap
// extract. The renderer's stress feature knows nothing of OpenStreetMap: it
// takes generic meshes and instances (stress_content.hpp), and this file is
// only the first thing that builds them.
//
// Positions are metres east and north of the scene's anchor, float, in the
// extractor's projection (Anchor::m_per_deg_*), so a million trees need no
// per-frame rebasing (DR-03). The height is not stored: the loader samples
// the terrain's surface function at load (stress_content.hpp), so the scene
// stands on whatever the theatre in use says the ground is.
//
// Layout, little endian, no padding:
//
//   header    8  char   magic "VSCENE01"
//             4  u32    version (kSceneVersion)
//             4  u32    flags (0)
//             8  f64    anchor latitude, degrees
//             8  f64    anchor longitude, degrees
//             8  f64    anchor height above the ellipsoid, m
//             8  f64    metres per degree of latitude (east/north projection)
//             8  f64    metres per degree of longitude
//             8  u64    seed of the tree scatter
//             4  u32    building count
//             4  u32    ribbon count
//             4  u32    tree count
//             4  u32    reserved (0)
//   building  f32 east, f32 north (the footprint's origin), f32 height (m),
//             u32 n, n x (f32 x, f32 y): the ring's vertices, metres from the
//             origin, open (the first vertex is not repeated), any winding
//   ribbon    u32 kind (RibbonKind), f32 width (m), u32 n, n x (f32 east, f32 north)
//   tree      f32 east, f32 north, f32 scale, f32 yaw (radians, about up)
//   trailer   u64      FNV-1a 64 of every byte before it
//
// OpenStreetMap data is ODbL: a scene file derived from it stays on the
// machine that made it (never committed, never uploaded), and wherever a
// picture of it is published the line "(c) OpenStreetMap contributors" goes
// with it (DR-14, DR-21).
#pragma once

#include <viper/render/math.hpp>

#include <cstdint>
#include <filesystem>
#include <span>
#include <string>
#include <vector>

namespace viper::render::stress {

inline constexpr std::uint32_t kSceneVersion = 1;

// The scene's origin and the projection its east/north numbers are in.
struct Anchor {
    double latitude_deg = 0.0;
    double longitude_deg = 0.0;
    double height_m = 0.0;  // above the ellipsoid
    double m_per_deg_lat = 0.0;
    double m_per_deg_lon = 0.0;
    friend bool operator==(const Anchor&, const Anchor&) = default;
};

enum class RibbonKind : std::uint32_t { Road = 0, Waterway = 1 };

struct Building {
    float east = 0.0F;
    float north = 0.0F;
    float height_m = 0.0F;
    std::vector<float2> ring;
    friend bool operator==(const Building&, const Building&) = default;
};

struct Ribbon {
    RibbonKind kind = RibbonKind::Road;
    float width_m = 0.0F;
    std::vector<float2> points;  // east, north
    friend bool operator==(const Ribbon&, const Ribbon&) = default;
};

struct TreeRecord {
    float east = 0.0F;
    float north = 0.0F;
    float scale = 1.0F;  // multiplies the tree's nominal height
    float yaw = 0.0F;
    friend bool operator==(const TreeRecord&, const TreeRecord&) = default;
};
static_assert(sizeof(TreeRecord) == 16);

struct SceneFile {
    Anchor anchor;
    std::uint64_t seed = 0;
    std::vector<Building> buildings;
    std::vector<Ribbon> ribbons;
    std::vector<TreeRecord> trees;
};

[[nodiscard]] std::vector<std::uint8_t> write_scene(const SceneFile& scene);
// False (with `error`) for anything that is not a scene file this version
// reads: wrong magic or version, a short or oversized body, a failed checksum.
[[nodiscard]] bool read_scene(std::span<const std::uint8_t> bytes, SceneFile& out,
                              std::string& error);
[[nodiscard]] bool load_scene(const std::filesystem::path& path, SceneFile& out,
                              std::string& error);
// FNV-1a 64 of a whole file: what the bench row states as the scene's identity.
[[nodiscard]] std::uint64_t scene_hash(std::span<const std::uint8_t> bytes) noexcept;

// A tiny scene that needs no OpenStreetMap data: a grid of boxes and L-shaped
// blocks of varied height, a road and a stream across it, and a seeded scatter
// of trees, around `anchor`. For unit tests and the lavapipe smoke run
// (`viper --stress generated`).
[[nodiscard]] SceneFile make_test_scene(const Anchor& anchor, std::uint64_t seed);

// The anchor of the generated scene: the middle of the committed test theatre
// (data/terrain/nellis-test), north-east of the runway-end threshold.
[[nodiscard]] Anchor test_scene_anchor();

}  // namespace viper::render::stress
