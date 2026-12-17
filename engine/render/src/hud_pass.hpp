// The collimated HUD: line segments between body-axis directions, one
// instanced quad each, drawn at infinity and clipped to the combiner's field.
//
// It is drawn on the output image after tonemapping, at the output's full
// resolution, so it stays sharp whatever the render scale (and an upscaler
// added later never smears it). Symbols show only where the scene pass saw
// the combiner glass: the glass writes coverage into the scene target's
// alpha, so the canopy frame, the glareshield or anything else in front of
// the combiner hides them, per view.
//
// A feature (feature.hpp, kHud) drawn on outputs, for the main view only:
// it reads the main view's target (set_source).
#pragma once

#include "context.hpp"
#include "feature.hpp"
#include "view_target.hpp"

#include <viper/render/math.hpp>

#include <array>
#include <span>
#include <utility>
#include <vector>

namespace viper::render {

class HudPass final : public Feature {
public:
    static constexpr std::uint32_t kMaxSegments = 16384;

    explicit HudPass(RenderContext& ctx);
    ~HudPass() override;

    [[nodiscard]] bool ok() const noexcept { return ok_; }

    [[nodiscard]] std::string_view name() const override { return "hud"; }
    [[nodiscard]] FeatureMask bit() const override { return features::kHud; }
    // Copy this frame's segments into the frame slot's buffer.
    void extract(const Scene& scene, std::span<const CullView> cull, std::uint32_t slot) override;
    // Draw the view's HUD onto the output, lines about as wide in angle as
    // on a 1080p monitor's 70 degrees.
    void add_output_passes(OutputContext& out) override;
    // Read the combiner mask from this target from now on (only when no
    // frame in flight still reads the old one).
    void set_source(const ViewTarget& target);
    // Pipeline for an output format (kept with those made before: the
    // window and the headset may differ).
    // False (logged) if a pipeline cannot be built.
    [[nodiscard]] bool create_output_pipelines(VkFormat output_format) override;

private:
    // Draw camera `view`'s HUD onto `output`, lines `line_px` pixels wide.
    void add_pass(RenderGraph& graph, VkDescriptorSet frame_set, std::uint32_t slot,
                  ViewTarget& source, std::uint32_t view, Image& output, VkExtent2D output_extent,
                  float line_px);

    RenderContext& ctx_;
    bool ok_ = false;
    std::array<Buffer, kFramesInFlight> segments_{};
    std::array<VkDescriptorSet, kFramesInFlight> sets_{};
    std::array<std::uint32_t, kFramesInFlight> counts_{};
    VkDescriptorSetLayout set_layout_ = VK_NULL_HANDLE;
    VkPipelineLayout layout_ = VK_NULL_HANDLE;
    std::vector<std::pair<VkFormat, VkPipeline>> pipes_;  // by output format
};

}  // namespace viper::render
