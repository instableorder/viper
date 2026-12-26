// What the stress feature draws (features::kStress, DR-56): a generic mesh
// pool and instance table, with no idea where the meshes came from. The
// stress scene (stress_scene.hpp) is its first client; the glTF model pass
// is meant to move onto it later.
//
// Meshes go into one shared vertex buffer and one index buffer. Each is
// either Unique (one instance, such as a building: one indirect draw each,
// compacted by the cull pass and drawn with vkCmdDrawIndexedIndirectCount) or
// Instanced (many instances of one mesh, such as a tree: one indirect draw
// whose instance count the cull pass writes). Instances stand in the scene
// frame: the anchor's tangent plane, x east, y north, z up, in metres, so a
// float is millimetres anywhere in a scene box and nothing is rebased per
// frame (DR-03).
//
// build_content() turns a SceneFile into this; cull_params() and
// cull_reference() (stress_cull.hpp) are the CPU form of the GPU cull.
#pragma once

#include <viper/render/math.hpp>
#include <viper/render/stress_scene.hpp>

#include <cstddef>
#include <cstdint>
#include <functional>
#include <optional>
#include <span>
#include <vector>

namespace viper::render::stress {

// Faces are flat, and a triangle is lit with the normal of its first vertex, so
// triangles share vertices across an edge: a box needs its 8 corners only.
struct Vertex {
    float3 position;
    float3 normal;  // of the triangles that start here; zero if none does
};
static_assert(sizeof(Vertex) == 24);

struct MeshData {
    std::vector<Vertex> vertices;
    std::vector<std::uint32_t> indices;  // counter-clockwise triangles seen from outside
};

struct Sphere {
    float3 centre;
    float radius = 0.0F;
};

[[nodiscard]] Sphere bounding_sphere(const MeshData& mesh);

// A building: the footprint ring (metres from the mesh origin, any winding,
// open) extruded from z_bottom to z_top, with a flat roof (ear clipping). Empty
// if the ring has fewer than three distinct points, no area, or crosses itself.
[[nodiscard]] MeshData extrude_footprint(std::span<const float2> ring, float z_bottom, float z_top);
// A flat ribbon of `width` along a polyline (x, y horizontal, z the height of
// the centre line), facing up; the corners are mitred. Empty for fewer than
// two distinct points.
[[nodiscard]] MeshData ribbon_strip(std::span<const float3> centreline, float width);
// One low-poly opaque tree crown, 1 m tall on z, about 0.64 m wide, standing
// on z = 0: scaled by the instance (a facet mesh: 24 triangles). Chosen over
// alpha-tested billboards, whose overdraw and alpha-to-coverage would confound
// the measurement of the draw path.
[[nodiscard]] MeshData tree_crown();
// The crown for trees a few pixels tall: 6 triangles, as tall and within a few
// percent as large as the crown, from the side and from above.
[[nodiscard]] MeshData tree_far_crown();

enum class MeshMode : std::uint8_t {
    Unique = 0,     // one indirect draw per visible instance
    Instanced = 1,  // one indirect draw, instance count from the cull pass
};

struct Instance {
    float3 position;  // scene frame, metres
    float scale = 1.0F;
    float yaw = 0.0F;  // radians about up
    std::int32_t mesh = 0;
    std::int32_t material = 0;
    // The metres the cull's size limit looks at: a building's height above the
    // ground, or a third of its half diagonal if that is more (a large flat roof is
    // seen from above), a ribbon's width; 0: no size limit (trees).
    float size = 0.0F;
    // 1: near the size limit its part above z = 0 flattens into the ground. A whole word, so
    // the struct has no padding and identical content compares byte for byte.
    std::int32_t sinks = 0;
    // A building's height above the ground, m, for its sun shadow; 0: casts
    // none (ribbons lie flat; trees are limited by the map's level instead).
    float height = 0.0F;
    Sphere sphere;  // bounding sphere in the scene frame, from the mesh, scale and yaw
};

// The scene frame: the anchor's tangent plane (east, north, up) in ECEF.
struct SceneFrame {
    sim::Vec3 origin_ecef;  // the anchor
    Mat3d to_ecef;          // scene axes to ECEF: to_ecef * v
};
[[nodiscard]] SceneFrame make_frame(const Anchor& anchor);
// A geodetic point in the scene frame (ground heights are sampled in geodetic
// terms; the frame's own east/north differ from the projection's by metres at
// tens of km, which is why a point is always converted through ECEF).
[[nodiscard]] float3 scene_position(const SceneFrame& frame, double latitude_deg,
                                    double longitude_deg, double height_m);
[[nodiscard]] sim::Vec3 scene_to_ecef(const SceneFrame& frame, const float3& p);

class StressContent {
public:
    struct Mesh {
        MeshData data;
        MeshMode mode = MeshMode::Unique;
        Sphere bounds;               // of the mesh, in its own frame
        std::int32_t far_mesh = -1;  // drawn instead where an instance is small on screen
    };

    explicit StressContent(const SceneFrame& frame = {}) : frame_(frame) {}

    // Mesh and material ids, in the order added.
    // `far_mesh`, for an Instanced mesh: an Instanced mesh added before, with no
    // instances of its own, for this one's small instances; -1: none.
    std::int32_t add_mesh(MeshData data, MeshMode mode, std::int32_t far_mesh = -1);
    std::int32_t add_material(float3 albedo);
    // `mesh` must be a mesh added before. The sphere is worked out here.
    void add_instance(std::int32_t mesh, std::int32_t material, float3 position, float scale,
                      float yaw, float size, std::int32_t sinks = 0, float height = 0.0F);

    [[nodiscard]] const SceneFrame& frame() const noexcept { return frame_; }
    [[nodiscard]] std::span<const Mesh> meshes() const noexcept { return meshes_; }
    [[nodiscard]] std::span<const Instance> instances() const noexcept { return instances_; }
    [[nodiscard]] std::span<const float3> materials() const noexcept { return materials_; }
    // Instances of meshes in `mode`.
    [[nodiscard]] std::size_t instance_count(MeshMode mode) const noexcept;
    [[nodiscard]] std::size_t vertex_count() const noexcept;
    [[nodiscard]] std::size_t index_count() const noexcept;

private:
    SceneFrame frame_;
    std::vector<Mesh> meshes_;
    std::vector<Instance> instances_;
    std::vector<float3> materials_;
};

// Ground height above the ellipsoid, metres, at a geodetic point; empty where
// the theatre has none (that object is skipped).
using HeightFn = std::function<std::optional<double>(double latitude_deg, double longitude_deg)>;

struct BuildOptions {
    float tree_height_m = 7.0F;            // a tree of scale 1
    float foundation_m = 3.0F;             // walls reach this far below the lowest ground
    float road_lift_m = 0.3F;              // ribbons float above the sampled ground by this
    float waterway_lift_m = 0.15F;         //   (the drawn terrain is coarser than the samples)
    float ribbon_step_m = 20.0F;           // centre lines are resampled to at most this spacing
    std::size_t ribbon_chunk_points = 40;  // a ribbon is cut into meshes of about this many points
};

struct BuildStats {
    std::size_t buildings = 0;
    std::size_t buildings_skipped_ring = 0;    // no usable footprint
    std::size_t buildings_skipped_ground = 0;  // outside the theatre's heights
    std::size_t ribbon_chunks = 0;
    std::size_t trees = 0;
    std::size_t trees_skipped_ground = 0;
    std::size_t vertices = 0;
    std::size_t indices = 0;
};

// The materials, in order: buildings (four shades), road, waterway, tree.
inline constexpr std::int32_t kBuildingMaterials = 4;
inline constexpr std::int32_t kRoadMaterial = 4;
inline constexpr std::int32_t kWaterwayMaterial = 5;
inline constexpr std::int32_t kTreeMaterial = 6;

[[nodiscard]] StressContent build_content(const SceneFile& scene, const HeightFn& ground,
                                          const BuildOptions& options, BuildStats& stats);

}  // namespace viper::render::stress
