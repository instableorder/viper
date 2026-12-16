// MSAA resolve of the scene target (shaders/resolve.frag): a fullscreen pass
// over every view that averages the samples with weights that keep
// high-contrast edges smooth after tonemapping. Only used with MSAA.
#pragma once

#include "context.hpp"
#include "view_target.hpp"

namespace viper::render {

class ResolvePass {
public:
    explicit ResolvePass(RenderContext& ctx);
    ResolvePass(const ResolvePass&) = delete;
    ResolvePass& operator=(const ResolvePass&) = delete;
    ResolvePass(ResolvePass&&) = delete;
    ResolvePass& operator=(ResolvePass&&) = delete;
    ~ResolvePass();

    [[nodiscard]] bool ok() const noexcept { return ok_; }

    // Read from this target's samples from now on (only when no frame in flight
    // still reads the old one).
    void set_source(const ViewTarget& target);
    // False (logged) if a pipeline cannot be built.
    [[nodiscard]] bool create_pipelines(const TargetFormat& format);
    // Resolve target.msaa into target.color.
    void add_pass(RenderGraph& graph, VkDescriptorSet frame_set, ViewTarget& target);

private:
    RenderContext& ctx_;
    bool ok_ = false;
    VkDescriptorSetLayout set_layout_ = VK_NULL_HANDLE;
    VkDescriptorSet set_ = VK_NULL_HANDLE;
    VkPipelineLayout layout_ = VK_NULL_HANDLE;
    VkPipeline pipe_ = VK_NULL_HANDLE;
};

}  // namespace viper::render
