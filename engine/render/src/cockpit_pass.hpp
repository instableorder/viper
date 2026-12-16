// The placeholder cockpit (cockpit.hpp) in the scene pass: opaque parts
// after the HUD so the frame covers the symbols, then the glass, blended.
#pragma once

#include "context.hpp"

namespace viper::render {

class CockpitPass {
public:
    explicit CockpitPass(RenderContext& ctx);
    CockpitPass(const CockpitPass&) = delete;
    CockpitPass& operator=(const CockpitPass&) = delete;
    CockpitPass(CockpitPass&&) = delete;
    CockpitPass& operator=(CockpitPass&&) = delete;
    ~CockpitPass();

    [[nodiscard]] bool ok() const noexcept { return ok_; }

    // False (logged) if a pipeline cannot be built.

    [[nodiscard]] bool create_pipelines(const TargetFormat& format);
    void draw_opaque(PassContext& ctx, VkDescriptorSet frame_set) const;
    void draw_glass(PassContext& ctx, VkDescriptorSet frame_set) const;

private:
    void draw(PassContext& ctx, VkDescriptorSet frame_set, VkPipeline pipe, std::uint32_t first,
              std::uint32_t count) const;

    RenderContext& ctx_;
    bool ok_ = false;
    Buffer vertices_;
    std::uint32_t opaque_count_ = 0;
    std::uint32_t glass_count_ = 0;
    VkPipelineLayout layout_ = VK_NULL_HANDLE;
    VkPipeline opaque_pipe_ = VK_NULL_HANDLE;
    VkPipeline glass_pipe_ = VK_NULL_HANDLE;
};

}  // namespace viper::render
