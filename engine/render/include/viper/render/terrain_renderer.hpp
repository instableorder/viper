// Terrain rendering (M5, DR-10 / DR-12; terrain plan PR 3): streams the
// baked theatre to the GPU as a quadtree of nodes, level of detail by
// distance (terrain_lod.hpp).
//
// A node is textures, not a mesh: heights (16-bit, 4 samples per mesh cell
// and a one-sample border) and the albedo, one layer each per resident
// node, plus its curved frame in a slot table. Every node is drawn by a
// grid with skirts whose density follows its relief (terrain_lod.hpp), one
// instanced draw per density: the vertex shader places each vertex from the
// frame and the height texture and blends its height to the parent's across
// the outer part of its level's range. Normals are computed per pixel from
// the height texture, so distant mountains are lit at the data's resolution
// on coarse meshes, and albedo and normals fade to the parent's over the
// same band.
//
// Heights come from the theatre's base surface (terrain::BaseSurface,
// bicubic through the posts) of the finest level at or above the node; the
// albedo is the node's own imagery tile, or a crop of the nearest
// ancestor's, or a colour per surface material where there is no imagery.
// With BC7 imagery (theatre format 2, terrain plan PR 5) tiles are uploaded
// as baked, and a node without a tile of its own has no albedo layer: it
// samples its nearest ancestor's layer through a uv scale and offset in its
// instance record (ancestors of drawn nodes are always resident). JPEG
// theatres keep the RGBA8 path with cropped copies.
// Nodes refine down to the finest imagery level (0.6 m pixels over Nellis)
// or two levels below the finest heights, whichever is deeper.
//
// Loading runs on worker threads, each with its own Theatre (the sim's
// environment service is separate, DR-12); the render thread only selects
// nodes, copies finished ones into fixed GPU slots and draws. A node is only
// split once it and all four children are resident, so the surface never
// has holes, and a parent stays resident while its children are drawn.
//
// Shadows of the terrain on itself (terrain plan PR 6) are cached per node:
// a 128 x 128 layer holds, for each point, the elevation angle of the
// terrain horizon towards the sun's compass direction. A compute pass fills
// it when the node arrives and again once the sun's azimuth has drifted by
// half a degree, at most kMaxShadowJobs nodes a frame: never-cached nodes
// first, then stale ones, each near to far (a stale cache is wrong by half
// a degree of azimuth; a new node drawn with another node's shadows is
// wrong outright); the
// sun's elevation can change freely in between. Rays march first through the
// node's own heights, then through a theatre-wide 40 m height field out to
// about 60 km, with the earth's curvature. Shading compares the angle with
// the sun's elevation over a soft penumbra: one texture read.
//
// Close up, detail materials (terrain plan PR 7, DR-54) draw tiling
// textures into the ground: each node carries a 64 x 64 map of its surface
// classes, each class names one material of the set (steep ground turns to
// the slope material), and the shader blends the up to five materials around
// a pixel by their heights. The imagery keeps the colour: a material only
// adds its variation around its own mean, so the desert keeps its real hues;
// its normal map adds relief to the lighting. Both fade out with distance
// (fully on inside about 300 m, gone at about 1.5 km). Without a material
// set the terrain is drawn from the imagery alone.
//
// Beyond the root tiles the backdrop takes over: one mesh on the ellipsoid
// around the theatre, out to about 900 km, so the ground reaches the horizon
// from any height a jet flies at. Its heights start at the terrain's edge and
// settle to the mean height around the theatre within a few tens of km; it is
// shaded with the uniform ground albedo, lit and hazed like the terrain.
#pragma once

#include <viper/render/gpu.hpp>
#include <viper/render/graph.hpp>
#include <viper/render/math.hpp>
#include <viper/render/terrain_lod.hpp>
#include <viper/terrain/tile.hpp>

namespace viper::terrain {
class Theatre;
}

#include <array>
#include <atomic>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <filesystem>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <thread>
#include <utility>
#include <vector>

namespace viper::render {

// How the drawn nodes' grids are chosen (terrain_lod.hpp).
enum class TerrainMesh : std::uint8_t {
    Fixed,     // the same grid for every node
    Adaptive,  // coarser where the ground is flat
    Fine,      // and finer on the nearest ridges, within a triangle budget
};
[[nodiscard]] std::string_view terrain_mesh_name(TerrainMesh m) noexcept;
[[nodiscard]] std::optional<TerrainMesh> parse_terrain_mesh(std::string_view name) noexcept;

struct TerrainOptions {
    std::filesystem::path theatre;
    std::uint32_t slots = 2048;  // resident nodes (GPU memory: about 300 KB each with BC7)
    std::uint32_t workers = 2;   // loading threads
    double lod_pixels = 3.0;     // a mesh cell spans at most this many pixels (terrain_lod.hpp);
                                 // overwritten from RenderSettings each update (terrain_pass.cpp)
    std::uint32_t uploads_per_frame = 24;
    // Detail material set (tools/materials/build.py); empty or missing:
    // imagery only.
    std::filesystem::path materials;
    // Nodes also carry the next finer level's imagery where it exists, so it
    // reaches twice as far at the same mesh. GPU memory per slot: about 1 MB
    // more for JPEG imagery, 350 KB for BC7.
    bool sharp_photos = false;
};

// One view as the terrain selection needs it.
struct CullView {
    sim::Vec3 eye{};  // ECEF
    Mat3d ecef_to_cam;
    Fov fov;
    double pixels_per_tangent = 1000.0;  // viewport height / (tan up + tan down)
};

struct TerrainStats {
    std::uint32_t drawn = 0;
    std::uint32_t resident = 0;
    std::uint32_t pending = 0;  // requested, not yet uploaded
    std::uint32_t uploaded_this_frame = 0;
    std::uint64_t loads = 0;
    std::uint32_t deepest_level = 0;
    double load_ms_mean = 0.0;               // worker time per node
    std::uint32_t shadow_updates = 0;        // shadow caches computed this frame
    std::uint64_t shadow_updates_total = 0;  // since start (the log samples single frames)
    double lod_pixels = 0.0;                 // used by the last selection
    double range_cells = 0.0;                // effective mesh cells drawn (clamped at kMinCells)
    // Drawn nodes per mesh density (terrain_lod::kDensities).
    std::array<std::uint32_t, terrain_lod::kDensityCount> drawn_by_density{};
    std::uint64_t triangles = 0;  // of the drawn nodes, skirts included, once
    TerrainMesh mesh = TerrainMesh::Adaptive;
    double mesh_pixels = 0.0;  // the error on screen a coarser grid may have
};

// The mesh part of the stats as one line.
[[nodiscard]] std::string mesh_summary(const TerrainStats& s);

class TerrainRenderer {
public:
    static constexpr int kGrid = terrain_lod::kGrid;
    // 259: 4 samples per cell of kGrid, border 1
    static constexpr std::uint32_t kHeightSize = terrain_lod::kSamples + 3;
    static constexpr std::uint32_t kTexSize = 256;
    static constexpr std::uint32_t kTexMips = 9;
    static constexpr std::uint32_t kSharpSize = 2 * kTexSize;  // TerrainOptions::sharp_photos
    static constexpr std::uint32_t kHorizonSize = 128;         // shadow cache texels per node side
    static constexpr std::uint32_t kClassSize = 64;            // surface class texels per node side

    // The backdrop's vertices (the nodes have none: the grid is implicit).
    struct Vertex {
        float pos[3];
        std::int8_t normal[4];
        std::uint16_t uv[2];
    };
    static_assert(sizeof(Vertex) == 20);

    TerrainRenderer(Gpu& gpu, const TerrainOptions& options);
    TerrainRenderer(const TerrainRenderer&) = delete;
    TerrainRenderer& operator=(const TerrainRenderer&) = delete;
    TerrainRenderer(TerrainRenderer&&) = delete;
    TerrainRenderer& operator=(TerrainRenderer&&) = delete;
    ~TerrainRenderer();

    [[nodiscard]] bool ok() const noexcept { return ok_; }
    [[nodiscard]] const std::string& error() const noexcept { return error_; }
    [[nodiscard]] Image& albedo() noexcept { return albedo_; }
    // The nodes' imagery one level finer (a 1-layer stand-in without sharp_photos).
    [[nodiscard]] Image& sharp_albedo() noexcept { return sharp_albedo_; }
    [[nodiscard]] Image& heights() noexcept { return heights_; }
    // Detail materials: classes per node (R8_UINT, texelFetch), the set's
    // albedo and normal arrays, and its gpu::TerrainDetail record. Present
    // (as 1-layer stand-ins) without a set too.
    [[nodiscard]] Image& classes() noexcept { return classes_; }
    // The gloss of these classes' materials (R8), to be filtered.
    [[nodiscard]] Image& gloss() noexcept { return gloss_; }
    [[nodiscard]] Image& detail_albedo() noexcept { return detail_albedo_; }
    [[nodiscard]] Image& detail_normal() noexcept { return detail_normal_; }
    [[nodiscard]] Buffer& detail_buffer() noexcept { return detail_; }
    [[nodiscard]] bool materials() const noexcept { return materials_; }
    [[nodiscard]] Buffer& slot_buffer() noexcept { return slot_table_; }
    [[nodiscard]] Buffer& instance_buffer() noexcept { return instances_; }
    // Shadow cache (GENERAL layout) and the theatre-wide height field its
    // rays march through; shadows() is false if the GPU cannot write it.
    [[nodiscard]] Image& horizon() noexcept { return horizon_; }
    [[nodiscard]] Image& shadow_field() noexcept { return field_; }
    [[nodiscard]] bool shadows() const noexcept { return shadows_; }

    // One node's shadow cache to (re)compute this frame.
    struct ShadowJob {
        std::uint32_t slot;
        float4 rect;  // the node's corner and size in the height field (uv)
        float4 step;  // xy: node uv per metre towards the sun; zw: field uv per metre
    };
    [[nodiscard]] std::span<const ShadowJob> shadow_jobs() const noexcept { return jobs_; }
    // Field heights: metres = x + y * texel.
    [[nodiscard]] float4 field_scale() const noexcept { return field_scale_; }
    // The sun (ECEF unit vector) for this frame, before update().
    void set_sun(const sim::Vec3& sun_ecef);
    // TerrainOptions::lod_pixels from the next update() on.
    void set_lod_pixels(double pixels) noexcept { options_.lod_pixels = pixels; }
    // `pixels` is the error on screen a coarser grid may have. From the next
    // update() on.
    void set_mesh(TerrainMesh mesh, double pixels) noexcept {
        mesh_ = mesh;
        mesh_pixels_ = pixels;
    }
    [[nodiscard]] const TerrainStats& stats() const noexcept { return stats_; }

    // Choose the nodes to draw for these views and queue what is missing.
    // `lod_eye` is where distances for the level of detail are measured
    // from (the middle of the main view's eyes), `pixels_per_tangent` the
    // main view's; `frame` is the frame-in-flight slot whose instance list
    // is written.
    void update(std::span<const CullView> views, const sim::Vec3& lod_eye,
                double pixels_per_tangent, std::uint32_t frame);
    // Take finished nodes into `staging` (host-visible), at most `max_bytes`
    // and for about `max_ms` of CPU time, and make them resident; the rest
    // wait for later frames. True if there is anything to copy this frame.
    bool prepare_upload(Buffer& staging, std::uint64_t max_bytes, double max_ms);
    // Record the copies prepare_upload() staged. The slot table's barriers
    // come from the render graph (the upload pass declares it); the height
    // and albedo layers, one per node, get their own here.
    void record_upload(VkCommandBuffer cmd);
    // Draw the selected nodes, one instanced draw per mesh density, the
    // finest first; positions relative to `ref_eye`.
    void draw(PassContext& ctx, VkPipelineLayout layout, const sim::Vec3& ref_eye) const;
    // Draw the backdrop: the ground around the theatre out to the horizon.
    void draw_backdrop(PassContext& ctx, VkPipelineLayout layout, const sim::Vec3& ref_eye,
                       std::uint32_t material) const;

    [[nodiscard]] const terrain_lod::Ranges& ranges() const noexcept { return ranges_; }

    // True when nothing is pending, shadow caches included (tests and
    // screenshots).
    [[nodiscard]] bool idle() const;

    struct NodeData;  // built by the workers (terrain_renderer.cpp)

private:
    enum class State : std::uint8_t { Requested, Resident };
    struct Node {
        State state = State::Requested;
        std::uint32_t slot = UINT32_MAX;
        sim::Vec3 origin{};  // ECEF of the frame origin
        sim::Vec3 center{};  // bounding sphere
        double radius = 0.0;
        std::uint64_t last_used = 0;
        bool detail = false;            // surface detail here: may refine to the finest level
        bool own_albedo = true;         // has an albedo layer (else an ancestor's, BC7 mode)
        bool sharp = false;             // has a sharp_albedo_ layer
        std::uint64_t sun_version = 0;  // shadow cache made for this sun azimuth (0: none)
        terrain_lod::NodeErrors errors{};
        double top = 0.0;  // highest height, m above the ellipsoid
    };

    // Shadow caches computed per frame, new and stale nodes together: bounds
    // the compute pass's time.
    static constexpr std::size_t kMaxShadowJobs = 32;

    void worker_main(std::uint32_t index);
    void build_backdrop(const terrain::Theatre& th, std::uint32_t root_level);
    bool build_shadow_field(const terrain::Theatre& th);
    [[nodiscard]] ShadowJob shadow_job(const terrain::TileKey& k, std::uint32_t slot) const;
    [[nodiscard]] bool can_split(const terrain::TileKey& k, bool detail) const;
    // Albedo layer and uv transform for a node (gpu::TerrainInstance::albedo).
    [[nodiscard]] float4 albedo_ref(const terrain::TileKey& k) const;
    void bounds(const terrain::TileKey& k, sim::Vec3& center, double& radius) const;
    void select(const terrain::TileKey& k, std::span<const CullView> views, int depth);
    void request(const terrain::TileKey& k, double priority);
    [[nodiscard]] std::uint32_t take_slot();

    Gpu& gpu_;
    TerrainOptions options_;
    std::string error_;

    // Theatre index (render thread copy).
    std::vector<terrain::TileRect> height_rects_;
    std::vector<terrain::TileRect> image_rects_;
    std::vector<terrain::TileKey> roots_;
    double min_height_ = 0.0, max_height_ = 0.0;
    terrain_lod::Ranges ranges_;

    Buffer indices_;
    Buffer slot_table_;  // gpu::TerrainSlot per slot
    Buffer instances_;   // gpu::TerrainInstance, options_.slots per frame in flight
    struct Copy {
        std::uint32_t slot;
        VkDeviceSize slot_data;
        VkDeviceSize heights;
        VkDeviceSize texels;
        VkDeviceSize classes;
        VkDeviceSize gloss;
        VkDeviceSize sharp;
    };
    static constexpr VkDeviceSize kNoTexels = ~VkDeviceSize{0};  // Copy::texels, sharp: none
    std::vector<Copy> copies_;                                   // staged by prepare_upload()
    Buffer* staging_ = nullptr;
    Image heights_;
    Image albedo_;        // RGBA8, or BC7 when the theatre's imagery is (bc7_)
    Image sharp_albedo_;  // kSharpSize: the children's imagery, then albedo_'s mips
    Image horizon_;       // R8 horizon angle per node (kHorizonSize^2 per layer)
    Image classes_;       // R8_UINT surface classes per node (kClassSize^2 per layer)
    Image gloss_;         // R8 gloss of these classes (kClassSize^2 per layer)
    std::array<std::uint8_t, 256> class_gloss_{};  // by surface class
    Image detail_albedo_;
    Image detail_normal_;
    Buffer detail_;  // gpu::TerrainDetail
    bool load_materials(const terrain::Theatre& th);
    Image field_;  // R16 theatre-wide heights for the shadow rays

    // Shadow cache state: the field's box, the sun's horizontal direction
    // the caches were made for, and this frame's jobs.
    double field_south_ = 0, field_north_ = 0, field_west_ = 0, field_east_ = 0;
    float4 field_scale_{};
    sim::Vec3 sun_ecef_{0.0, 0.0, 1.0};
    double sun_east_ = 0.0, sun_north_ = 1.0;  // unit, at the theatre's middle
    std::uint64_t sun_version_ = 1;
    std::vector<ShadowJob> jobs_;

    // Backdrop ring (build_backdrop): its own vertices and indices.
    Buffer backdrop_vertices_;
    Buffer backdrop_indices_;
    sim::Vec3 backdrop_origin_{};
    sim::Vec3 runway_anchor_{};  // TerrainRunway positions are relative to it

    std::map<terrain::TileKey, Node> nodes_;
    std::vector<std::uint32_t> free_slots_;
    // This frame's drawn nodes, near to far (squared distance from lod_eye_).
    std::vector<std::pair<double, terrain::TileKey>> draw_list_;
    std::vector<std::pair<double, terrain::TileKey>> wanted_;
    sim::Vec3 lod_eye_{};  // the terrain origin of this frame's instance list
    std::uint64_t frame_ = 0;
    TerrainStats stats_;

    // Worker queue.
    mutable std::mutex mutex_;
    std::condition_variable wake_;
    std::deque<terrain::TileKey> queue_;
    std::vector<std::unique_ptr<NodeData>> done_;
    std::uint64_t loads_ = 0;
    double load_ms_sum_ = 0.0;
    std::vector<std::thread> workers_;

    std::uint32_t root_level_ = 0;
    std::array<terrain_lod::IndexRange, terrain_lod::kDensityCount> index_ranges_{};
    // This frame's instances per density, in the list's order: finest first.
    std::array<std::uint32_t, terrain_lod::kDensityCount> density_count_{};
    std::vector<std::uint8_t> densities_;  // per draw_list_ entry
    double mesh_pixels_ = 1.0;
    float skirt_per_metre_ = 0.0F;
    std::uint32_t backdrop_index_count_ = 0;
    std::uint32_t instance_base_ = 0;  // first instance of this frame's list
    std::uint32_t in_flight_ = 0;      // worker queue (mutex_)
    TerrainMesh mesh_ = TerrainMesh::Adaptive;
    bool bc7_ = false;  // the theatre's imagery is compressed
    bool sun_known_ = false;
    bool shadows_deferred_ = false;  // a node is waiting for its turn (kMaxShadowJobs)
    bool ok_ = false;
    bool shadows_ = false;
    bool materials_ = false;
    bool stop_ = false;  // worker queue (mutex_)
};

}  // namespace viper::render
