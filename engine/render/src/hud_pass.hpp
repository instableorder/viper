// The collimated HUD: line segments between body-axis directions, one
// instanced quad each, drawn at infinity and clipped to the combiner's field.
#pragma once

#include "context.hpp"

#include <viper/render/math.hpp>

#include <array>
#include <span>
#include <utility>

namespace viper::render {

class HudPass {
public:
    static constexpr std::uint32_t kMaxSegments = 16384;

    explicit HudPass(RenderContext& ctx);
    HudPass(const HudPass&) = delete;
    HudPass& operator=(const HudPass&) = delete;
    HudPass(HudPass&&) = delete;
    HudPass& operator=(HudPass&&) = delete;
    ~HudPass();

    [[nodiscard]] bool ok() const noexcept { return ok_; }

    // Copy this frame's segments into the frame slot's buffer.
    void update(std::uint32_t slot, std::span<const std::pair<float3, float3>> segments);

    void create_pipelines(const TargetFormat& format);
    void draw(PassContext& ctx, VkDescriptorSet frame_set, std::uint32_t slot) const;

private:
    RenderContext& ctx_;
    bool ok_ = false;
    std::array<Buffer, kFramesInFlight> segments_{};
    std::array<VkDescriptorSet, kFramesInFlight> sets_{};
    std::array<std::uint32_t, kFramesInFlight> counts_{};
    VkDescriptorSetLayout set_layout_ = VK_NULL_HANDLE;
    VkPipelineLayout layout_ = VK_NULL_HANDLE;
    VkPipeline pipe_ = VK_NULL_HANDLE;
};

}  // namespace viper::render
