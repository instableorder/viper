// Exposure and the filmic curve, from one layer of the scene target to an
// output image (the window's swapchain or a VR eye), scaled to the output's
// size. One pipeline per output format (the window and the headset may differ).
// Also draws the debug views (depth, velocity, luminance) in its place.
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

    // A descriptor set reading this target, one per view target (the
    // caller frees it with RenderContext::free_later when the target goes).
    [[nodiscard]] VkDescriptorSet create_source(const ViewTarget& target);
    // Pipeline for an output format (kept with those made before).
    // False (logged) if a pipeline cannot be built.
    [[nodiscard]] bool create_pipelines(VkFormat output_format);

    // What to show instead of the picture (shaders/shared.h, VIPER_VIEW_*).
    struct DebugView {
        int view = 0;
        double near_plane = 0.05;  // m, for the depth view
    };
    void add_pass(RenderGraph& graph, VkDescriptorSet frame_set, VkDescriptorSet source_set,
                  ViewTarget& source, std::uint32_t layer, Image& output, VkExtent2D output_extent,
                  const DebugView& debug);

private:
    RenderContext& ctx_;
    bool ok_ = false;
    VkDescriptorSetLayout set_layout_ = VK_NULL_HANDLE;
    VkPipelineLayout layout_ = VK_NULL_HANDLE;
    VkSampler nearest_ = VK_NULL_HANDLE;
    struct Pipes {
        VkFormat format = VK_FORMAT_UNDEFINED;
        VkPipeline picture = VK_NULL_HANDLE;  // the picture
        VkPipeline debug = VK_NULL_HANDLE;    // debug views
    };
    std::vector<Pipes> pipes_;  // by output format
};

}  // namespace viper::render
