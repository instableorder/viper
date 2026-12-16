// Terrain rendering (M5, DR-10 / DR-12): streams the baked theatre to the
// GPU as a quadtree of nodes with level of detail by projected size.
//
// Every node, at any level, is the same mesh: 64 x 64 cells (65 x 65 posts)
// over its quadtree tile, plus a skirt along each edge that hides the cracks
// where neighbours differ in level. Heights come from the finest baked
// height level at or above the node (bilinear between posts when the node is
// finer than the data, up to two levels); the texture is the node's own
// imagery tile, or a crop of the nearest ancestor's, or a colour per surface
// material where there is no imagery. Nodes refine down to the finest
// imagery level (0.6 m pixels over Nellis) or two levels below the finest
// heights, whichever is deeper.
//
// Loading runs on worker threads, each with its own Theatre (the sim's
// environment service is separate, DR-12); the render thread only selects
// nodes, copies finished ones into fixed GPU slots and draws. A node is only
// split once all four children are resident, so the surface never has holes.
#pragma once

#include <viper/render/gpu.hpp>
#include <viper/render/graph.hpp>
#include <viper/render/math.hpp>
#include <viper/terrain/tile.hpp>

#include <array>
#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <filesystem>
#include <map>
#include <memory>
#include <mutex>
#include <span>
#include <string>
#include <thread>
#include <vector>

namespace viper::render {

struct TerrainOptions {
    std::filesystem::path theatre;
    std::uint32_t slots = 1024;  // resident nodes (GPU memory: about 440 KB each)
    std::uint32_t workers = 2;   // loading threads
    double lod_pixels = 3.0;     // split while a cell spans more pixels than this
    std::uint32_t uploads_per_frame = 24;
    // Proof of concept (--sharp-terrain): per-pixel normals from bicubic
    // heights at full post resolution, procedural erosion detail on steep
    // rock (mesh and normals), cavity darkening and ray-marched terrain
    // shadows. Off: the M5 look, unchanged.
    bool sharp = false;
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
    double load_ms_mean = 0.0;  // worker time per node
};

class TerrainRenderer {
public:
    static constexpr int kGrid = 64;
    static constexpr int kPosts = kGrid + 1;
    static constexpr std::uint32_t kVertices = kPosts * kPosts + 4 * kPosts;
    static constexpr std::uint32_t kTexSize = 256;
    static constexpr std::uint32_t kTexMips = 9;
    static constexpr std::uint32_t kSunVisSize = 128;  // sharp mode: cached sun visibility per node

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
    // Sharp mode: per-node normal (rgb, ECEF) and cavity (a); theatre-wide
    // height field for the shadow rays. 1 x 1 placeholders otherwise.
    [[nodiscard]] Image& relief() noexcept { return relief_; }
    [[nodiscard]] Image& shadow_heights() noexcept { return shadow_; }
    // Sharp mode: sun visibility per node (R32F, GENERAL layout), written by
    // a compute pass for the nodes in shadow_jobs() and sampled by the
    // terrain shader: the shadow rays run once per node and sun position,
    // not per pixel and frame.
    [[nodiscard]] Image& sun_visibility() noexcept { return sunvis_; }
    struct ShadowJob {
        std::uint32_t slot;
        float4 rect;  // node's corner and size in the shadow height field (uv)
    };
    [[nodiscard]] const std::vector<ShadowJob>& shadow_jobs() const noexcept { return jobs_; }
    [[nodiscard]] const std::array<float, 4>& sun_step() const noexcept { return sun_step_; }
    [[nodiscard]] bool sharp() const noexcept { return options_.sharp; }
    // Direction to the sun (ECEF) for this frame's shadow rays (before update()).
    void set_sun(const sim::Vec3& sun_ecef);
    [[nodiscard]] const TerrainStats& stats() const noexcept { return stats_; }

    // Choose the nodes to draw for these views and queue what is missing.
    void update(std::span<const CullView> views);
    // Copy finished nodes to the GPU (records copies and their barriers).
    // `staging` is host-visible; `offset` advances.
    void upload(VkCommandBuffer cmd, Buffer& staging, VkDeviceSize& offset);
    // Draw the selected nodes; positions relative to `ref_eye`.
    void draw(PassContext& ctx, VkPipelineLayout layout, const sim::Vec3& ref_eye) const;

    [[nodiscard]] const Buffer& vertex_buffer() const noexcept { return vertices_; }
    [[nodiscard]] const Buffer& index_buffer() const noexcept { return indices_; }
    [[nodiscard]] std::uint32_t index_count() const noexcept { return index_count_; }

    // Block until nothing is pending (tests and screenshots): at most `ms`.
    [[nodiscard]] bool idle() const;

    struct NodeData;  // built by the workers (terrain_renderer.cpp)

private:
    enum class State : std::uint8_t { Requested, Resident };
    struct Node {
        State state = State::Requested;
        std::uint32_t slot = UINT32_MAX;
        sim::Vec3 origin{};  // ECEF of the vertex origin
        sim::Vec3 center{};  // bounding sphere
        double radius = 0.0;
        std::uint64_t last_used = 0;
        std::uint32_t sun_version = 0;  // sharp mode: sun the visibility was made for (0: none)
    };

    void worker_main(std::uint32_t index);
    [[nodiscard]] bool can_split(const terrain::TileKey& k) const;
    void bounds(const terrain::TileKey& k, sim::Vec3& center, double& radius) const;
    void select(const terrain::TileKey& k, std::span<const CullView> views, int depth);
    void request(const terrain::TileKey& k, double priority);
    [[nodiscard]] std::uint32_t take_slot();

    Gpu& gpu_;
    TerrainOptions options_;
    bool ok_ = false;
    std::string error_;

    // Theatre index (render thread copy).
    std::vector<terrain::TileRect> height_rects_;
    std::vector<terrain::TileRect> image_rects_;
    std::vector<terrain::TileKey> roots_;
    double min_height_ = 0.0, max_height_ = 0.0;

    Buffer vertices_;
    Buffer indices_;
    std::uint32_t index_count_ = 0;
    Image albedo_;
    Image relief_;
    Image shadow_;
    Image sunvis_;
    std::vector<ShadowJob> jobs_;
    sim::Vec3 sun_ref_{};            // sun of sun_version_
    std::uint32_t sun_version_ = 1;  // bumped when the sun has moved
    // Shadow height field bounds (degrees) and the sun step in its texture
    // coordinates per metre, tangent of the sun's elevation, mode flag.
    double sh_west_ = 0.0, sh_east_ = 0.0, sh_south_ = 0.0, sh_north_ = 0.0;
    std::array<float, 4> sun_step_{};

    std::map<terrain::TileKey, Node> nodes_;
    std::vector<std::uint32_t> free_slots_;
    std::vector<terrain::TileKey> slot_owner_;
    std::vector<terrain::TileKey> draw_list_;
    std::vector<std::pair<double, terrain::TileKey>> wanted_;
    std::uint64_t frame_ = 0;
    TerrainStats stats_;

    // Worker queue.
    mutable std::mutex mutex_;
    std::condition_variable wake_;
    std::deque<terrain::TileKey> queue_;
    std::vector<std::unique_ptr<NodeData>> done_;
    std::uint32_t in_flight_ = 0;
    std::uint64_t loads_ = 0;
    double load_ms_sum_ = 0.0;
    bool stop_ = false;
    std::vector<std::thread> workers_;
};

}  // namespace viper::render
