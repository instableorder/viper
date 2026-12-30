// The render graph (DR-10), first version.
//
// Each frame the renderer declares its passes in order, each with the images
// and buffers it reads and writes and how. The graph inserts the barriers
// between passes from those declarations (layouts, stages, access), so no
// pass records its own synchronisation, and it brackets every
// pass with GPU timestamps and counts its draws and triangles (DR-10: budget
// by work as well as by milliseconds).
//
// Every pass is a debug label in the command buffer (RenderDoc, Nsight and
// validation messages name it), and describe() lists the last frame's passes
// with the images each used (console: render passes).
//
// The derivation (derive_barriers) needs no device, so it has unit tests.
// The state an image or buffer carries is kept in it between frames: a
// buffer read by the last frame's shaders is waited for before this frame
// writes it.
//
// Not yet: reordering, transient memory aliasing and the async compute queue.
// Passes run in declaration order on the graphics queue.
#pragma once

#include <viper/render/gpu.hpp>

#include <array>
#include <cstdint>
#include <functional>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace viper::render {

enum class Use : std::uint8_t {
    ColorWrite,        // colour attachment (load or clear, store)
    DepthWrite,        // depth attachment, test and write
    DepthTest,         // depth attachment, test only (read-only layout)
    ResolveWrite,      // resolve attachment of a pass (written at its end)
    SampledGraphics,   // sampled in vertex or fragment shaders
    SampledCompute,    // sampled in compute shaders
    StorageWrite,      // storage image written by compute
    StorageReadWrite,  // read and written by compute
    TransferSrc,
    TransferDst,
    Present,  // hand the swapchain image to the presentation engine
};

struct ImageUse {
    Image* image = nullptr;
    Use use = Use::SampledGraphics;
};

enum class BufferUse : std::uint8_t {
    TransferSrc,
    TransferDst,
    Vertex,                    // vertex input
    Index,                     // index input
    Indirect,                  // indirect draw arguments and draw counts
    Uniform,                   // uniform buffer, any shader
    StorageReadGraphics,       // storage buffer read in vertex or fragment shaders
    StorageReadWriteFragment,  // read and written by fragment shaders
    StorageReadCompute,        // storage buffer read in compute shaders
    StorageWriteCompute,       // storage buffer written by compute
    StorageReadWriteCompute,   // read and written by compute
    StorageReadAll,  // read by any shader from here on (frame-wide data such as the exposure)
    HostRead,        // read back by the CPU after the frame's fence
};

struct BufferAccess {
    Buffer* buffer = nullptr;
    BufferUse use = BufferUse::StorageReadGraphics;
};

// The barriers one pass needs, from its declared uses and the state its
// images and buffers carry from the passes (and frames) before. Updates
// that state. Pure: records nothing, needs no device.
struct PassBarriers {
    std::vector<VkImageMemoryBarrier2> images;
    std::vector<VkBufferMemoryBarrier2> buffers;
};
[[nodiscard]] PassBarriers derive_barriers(std::span<const ImageUse> images,
                                           std::span<const BufferAccess> buffers);

// What the GPU counted while something was drawn, for all views of it together.
struct DrawCounts {
    std::string name;
    std::uint64_t triangles = 0;  // given to it, also by draws it filled in itself
    std::uint64_t in_view = 0;    // of those left after clipping, seen from behind or not
    std::uint64_t pixels = 0;     // shaded: with MSAA once for each triangle that touches one
};
// Adds up what has the same name and leaves out what drew nothing. Three numbers for each query,
// in the order of DrawCounts; `names`: one for each query.
[[nodiscard]] std::vector<DrawCounts> sum_draw_counts(std::span<const std::string> names,
                                                      std::span<const std::uint64_t> numbers);

// "terrain: 5.10 M triangles, 2.30 M in view of all eyes, 25.1 M pixels, 10.9 each".
[[nodiscard]] std::string draw_counts_text(const DrawCounts& c);

// Counts what is recorded while it lives.
class DrawCount {
public:
    DrawCount() = default;
    DrawCount(VkCommandBuffer cmd, VkQueryPool pool, std::uint32_t query);
    DrawCount(const DrawCount&) = delete;
    DrawCount& operator=(const DrawCount&) = delete;
    DrawCount(DrawCount&&) = delete;
    DrawCount& operator=(DrawCount&&) = delete;
    ~DrawCount();

private:
    VkCommandBuffer cmd_ = VK_NULL_HANDLE;
    VkQueryPool pool_ = VK_NULL_HANDLE;
    std::uint32_t query_ = 0;
};

class RenderGraph;

// What a pass records into and reports back.
struct PassContext {
    VkCommandBuffer cmd = VK_NULL_HANDLE;
    RenderGraph* graph = nullptr;
    std::uint32_t draws = 0;
    std::uint64_t triangles = 0;
    std::uint64_t dispatch_groups = 0;
};

struct PassStats {
    std::string name;
    double gpu_ms = 0.0;  // last measured (two frames behind), smoothed
    double raw_ms = 0.0;  // the same measurement, unsmoothed (the bench samples this)
    std::uint32_t draws = 0;
    std::uint64_t triangles = 0;
    std::uint64_t dispatch_groups = 0;
};

// Timestamps are written at the boundaries between passes: stamp i precedes pass i (and its
// barriers) and the last stamp follows the last pass, so N passes use N + 1 stamps and a pass
// is the difference of the two stamps around it.
[[nodiscard]] constexpr std::uint32_t stamps_per_slot(std::uint32_t passes) noexcept {
    return passes + 1;
}
// Index in the query pool of boundary 0 of a frame slot whose pool holds `capacity` passes.
[[nodiscard]] constexpr std::uint32_t first_stamp(std::uint32_t slot,
                                                  std::uint32_t capacity) noexcept {
    return slot * stamps_per_slot(capacity);
}

struct BoundaryTimes {
    std::vector<double> pass_ms;  // one per pass; 0 where the stamps run backwards
    double span_ms = 0.0;         // first stamp to last
};
// Turns a frame's boundary stamps (ticks) into pass times and the frame span.
[[nodiscard]] BoundaryTimes boundary_times(std::span<const std::uint64_t> stamps, double period_ns);

class RenderGraph {
public:
    static constexpr std::uint32_t kSlots = 2;  // frames in flight

    explicit RenderGraph(Gpu& gpu);
    RenderGraph(const RenderGraph&) = delete;
    RenderGraph& operator=(const RenderGraph&) = delete;
    RenderGraph(RenderGraph&&) = delete;
    RenderGraph& operator=(RenderGraph&&) = delete;
    ~RenderGraph();

    // Start declaring the frame for a frame-in-flight slot whose fence has
    // been waited on: picks up that slot's timestamps from its last use.
    void begin(std::uint32_t slot);
    void add_pass(std::string_view name, std::vector<ImageUse> uses,
                  std::function<void(PassContext&)> record);
    void add_pass(std::string_view name, std::vector<ImageUse> uses,
                  std::vector<BufferAccess> buffers, std::function<void(PassContext&)> record);
    // Record every declared pass with its barriers and timestamps.
    void execute(VkCommandBuffer cmd);

    // Whether the GPU counts triangles and pixels from the next execute() on.
    void set_counting(bool on) noexcept { counting_ = on && gpu_.pipeline_statistics(); }
    // While what this returns lives, what is drawn counts for `name`; does nothing unless counting
    // is on. Inside or outside of rendering, but not across its begin or end; not one in another.
    // `views`: of the rendering it is in; 0: not counted.
    [[nodiscard]] DrawCount count(VkCommandBuffer cmd, std::string_view name, std::uint32_t views);
    // Two frames ago; empty unless counting is on.
    [[nodiscard]] const std::vector<DrawCounts>& draw_counts() const noexcept { return counts_; }

    // Per pass, in the order of the last executed frame.
    [[nodiscard]] const std::vector<PassStats>& stats() const noexcept { return stats_; }
    // The last executed frame: one line per pass, its images and their use.
    // The lines are formatted here, on the first call after a frame.
    [[nodiscard]] const std::vector<std::string>& describe() const;
    [[nodiscard]] double gpu_total_ms() const noexcept;
    // First boundary stamp to last of the last read frame, unsmoothed (0 when untimed). The
    // passes partition it; a backwards stamp is clamped to 0, so the passes then sum to
    // more than the span and the difference is double-counted, not lost.
    [[nodiscard]] double frame_span_ms() const noexcept { return frame_span_ms_; }
    // Frames whose pass timestamps were not ready when the graph read them:
    // their raw times are 0, so a benchmark row carrying a non-zero count is
    // skewed.
    [[nodiscard]] std::uint64_t untimed_frames() const noexcept { return untimed_frames_; }

private:
    struct Pass {
        std::string name;
        std::vector<ImageUse> uses;
        std::vector<BufferAccess> buffers;
        std::function<void(PassContext&)> record;
    };
    // What describe() needs of an executed pass: copies, as the images and
    // buffers may be gone by the time it is asked for.
    struct Executed {
        std::string name;
        std::vector<std::pair<std::string, std::string_view>> uses;  // resource, use_name()
    };
    // Timestamp queries for `passes` per slot (grows with the frame).
    void create_queries(std::uint32_t passes);
    void write_stamp(VkCommandBuffer cmd, std::uint32_t boundary) const;
    void read_counts();

    Gpu& gpu_;
    VkQueryPool queries_ = VK_NULL_HANDLE;
    std::uint32_t capacity_ = 0;  // passes per slot the query pool holds (one stamp more each)
    std::uint32_t slot_ = 0;
    std::uint64_t untimed_frames_ = 0;
    double frame_span_ms_ = 0.0;
    std::array<std::vector<std::string>, kSlots> slot_names_{};
    static constexpr std::uint32_t kMostCounted = 64;  // queries per slot
    bool counting_ = false;
    VkQueryPool counters_ = VK_NULL_HANDLE;
    std::array<std::vector<std::string>, kSlots> counted_{};  // what each query was for
    std::vector<DrawCounts> counts_;
    std::array<std::vector<PassContext>, kSlots> slot_counts_{};
    std::vector<Pass> passes_;
    std::vector<PassStats> stats_;
    std::vector<Executed> executed_;  // the last frame's; kept to reuse its storage
    mutable std::vector<std::string> described_;
};

[[nodiscard]] std::string_view use_name(Use use) noexcept;
[[nodiscard]] std::string_view use_name(BufferUse use) noexcept;

}  // namespace viper::render
