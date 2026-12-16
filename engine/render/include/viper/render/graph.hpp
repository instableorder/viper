// The render graph (DR-10), first version.
//
// Each frame the renderer declares its passes in order, each with the images
// it reads and writes and how. The graph inserts the image barriers between
// passes from those declarations (layouts, stages, access), so no pass
// records its own synchronisation for graph images, and it brackets every
// pass with GPU timestamps and counts its draws and triangles (DR-10: budget
// by work as well as by milliseconds).
//
// Every pass is a debug label in the command buffer (RenderDoc, Nsight and
// validation messages name it), and describe() lists the last frame's passes
// with the images each used (console: render passes).
//
// Not yet: reordering, transient memory aliasing and the async compute queue.
// Passes run in declaration order on the graphics queue.
#pragma once

#include <viper/render/gpu.hpp>

#include <array>
#include <cstdint>
#include <functional>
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
    std::uint32_t draws = 0;
    std::uint64_t triangles = 0;
    std::uint64_t dispatch_groups = 0;
};

class RenderGraph {
public:
    static constexpr std::uint32_t kMaxPasses = 32;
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
    // Record every declared pass with its barriers and timestamps.
    void execute(VkCommandBuffer cmd);

    // Per pass, in the order of the last executed frame.
    [[nodiscard]] const std::vector<PassStats>& stats() const noexcept { return stats_; }
    // The last executed frame: one line per pass, its images and their use.
    [[nodiscard]] const std::vector<std::string>& describe() const noexcept { return described_; }
    [[nodiscard]] double gpu_total_ms() const noexcept;

private:
    struct Pass {
        std::string name;
        std::vector<ImageUse> uses;
        std::function<void(PassContext&)> record;
    };

    Gpu& gpu_;
    VkQueryPool queries_ = VK_NULL_HANDLE;
    std::uint32_t slot_ = 0;
    std::array<std::vector<std::string>, kSlots> slot_names_{};
    std::array<std::vector<PassContext>, kSlots> slot_counts_{};
    std::vector<Pass> passes_;
    std::vector<PassStats> stats_;
    std::vector<std::string> described_;
};

[[nodiscard]] std::string_view use_name(Use use) noexcept;

}  // namespace viper::render
