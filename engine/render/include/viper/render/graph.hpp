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
#include <vector>

namespace viper::render {

enum class Use : std::uint8_t {
    ColorWrite,       // colour attachment (load or clear, store)
    DepthWrite,       // depth attachment, test and write
    DepthTest,        // depth attachment, test only (read-only layout)
    ResolveWrite,     // resolve attachment of a pass (written at its end)
    SampledGraphics,  // sampled in vertex or fragment shaders
    SampledCompute,   // sampled in compute shaders
    StorageWrite,     // storage image written by compute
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
    Vertex,                   // vertex input
    Index,                    // index input
    Indirect,                 // indirect draw arguments and draw counts
    Uniform,                  // uniform buffer, any shader
    StorageReadGraphics,      // storage buffer read in vertex or fragment shaders
    StorageReadCompute,       // storage buffer read in compute shaders
    StorageWriteCompute,      // storage buffer written by compute
    StorageReadWriteCompute,  // read and written by compute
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

// What a pass records into and reports back.
struct PassContext {
    VkCommandBuffer cmd = VK_NULL_HANDLE;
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

    // Per pass, in the order of the last executed frame.
    [[nodiscard]] const std::vector<PassStats>& stats() const noexcept { return stats_; }
    // The last executed frame: one line per pass, its images and their use.
    [[nodiscard]] const std::vector<std::string>& describe() const noexcept { return described_; }
    [[nodiscard]] double gpu_total_ms() const noexcept;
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
    // Timestamp queries for `passes` per slot (grows with the frame).
    void create_queries(std::uint32_t passes);

    Gpu& gpu_;
    VkQueryPool queries_ = VK_NULL_HANDLE;
    std::uint32_t capacity_ = 0;  // passes per slot the query pool holds
    std::uint32_t slot_ = 0;
    std::uint64_t untimed_frames_ = 0;
    std::array<std::vector<std::string>, kSlots> slot_names_{};
    std::array<std::vector<PassContext>, kSlots> slot_counts_{};
    std::vector<Pass> passes_;
    std::vector<PassStats> stats_;
    std::vector<std::string> described_;
};

[[nodiscard]] std::string_view use_name(Use use) noexcept;
[[nodiscard]] std::string_view use_name(BufferUse use) noexcept;

}  // namespace viper::render
