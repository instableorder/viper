// Exposure and the filmic curve, from one layer of the scene target to an
// output image (the window's swapchain or a VR eye), scaled to the output's
// size. One pipeline per output format (the window and the headset may differ).
#pragma once

#include "context.hpp"
#include "view_target.hpp"

#include <viper/render/graph.hpp>

#include <utility>
#include <vector>

namespace viper::render {

class TonemapPass {
public:
    explicit TonemapPass(RenderContext& ctx);
    TonemapPass(const TonemapPass&) = delete;
    TonemapPass& operator=(const TonemapPass&) = delete;
    TonemapPass(TonemapPass&&) = delete;
    TonemapPass& operator=(TonemapPass&&) = delete;
    ~TonemapPass();

    [[nodiscard]] bool ok() const noexcept { return ok_; }

    // Read from this target from now on. Only while the GPU is idle (the
    // target was just created, after the device waited).
    void set_source(const ViewTarget& target);
    // Pipeline for an output format (kept with those made before).
    // False (logged) if a pipeline cannot be built.
    [[nodiscard]] bool create_pipelines(VkFormat output_format);

    void add_pass(RenderGraph& graph, VkDescriptorSet frame_set, ViewTarget& source,
                  std::uint32_t layer, Image& output, VkExtent2D output_extent);

private:
    RenderContext& ctx_;
    bool ok_ = false;
    VkDescriptorSetLayout set_layout_ = VK_NULL_HANDLE;
    VkDescriptorSet set_ = VK_NULL_HANDLE;
    VkPipelineLayout layout_ = VK_NULL_HANDLE;
    std::vector<std::pair<VkFormat, VkPipeline>> pipes_;  // by output format
};

}  // namespace viper::render
