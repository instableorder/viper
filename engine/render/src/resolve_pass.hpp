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

    // A descriptor set reading this target's samples, one per view target
    // (the caller frees it with RenderContext::free_later when the target
    // goes). Null without MSAA.
    [[nodiscard]] VkDescriptorSet create_source(const ViewTarget& target);
    // False (logged) if a pipeline cannot be built. Kept per format.
    [[nodiscard]] bool create_pipelines(const TargetFormat& format);
    void retain_pipelines(std::span<const TargetFormat> used);
    // Resolve target.msaa into target.color, reading through `source`.
    void add_pass(RenderGraph& graph, VkDescriptorSet frame_set, VkDescriptorSet source,
                  ViewTarget& target);

private:
    RenderContext& ctx_;
    bool ok_ = false;
    VkDescriptorSetLayout set_layout_ = VK_NULL_HANDLE;
    VkPipelineLayout layout_ = VK_NULL_HANDLE;
    struct Pipes {
        VkPipeline resolve = VK_NULL_HANDLE;
        void destroy(Gpu& gpu) { gpu.destroy_later(resolve); }
    };
    FormatCache<Pipes> pipes_;
};

}  // namespace viper::render
