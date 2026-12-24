// The hidden-area mask (viper/render/eye_mask.hpp), drawn first in the main
// view's scene pass: depth only, at the near plane, so every later draw fails
// the depth test there. Hidden pixels keep the cleared colour (black, alpha 0)
// and depth 1; the passes that read the target leave them out where it matters.
#pragma once

#include "feature.hpp"

#include <array>
#include <cstdint>
#include <span>
#include <string_view>

namespace viper::render {

class EyeMaskPass final : public Feature {
public:
    explicit EyeMaskPass(RenderContext& ctx);
    EyeMaskPass(const EyeMaskPass&) = delete;
    EyeMaskPass& operator=(const EyeMaskPass&) = delete;
    EyeMaskPass(EyeMaskPass&&) = delete;
    EyeMaskPass& operator=(EyeMaskPass&&) = delete;
    ~EyeMaskPass() override;

    [[nodiscard]] bool ok() const noexcept { return layout_ != VK_NULL_HANDLE; }
    // Both eyes' triangles; empty spans draw nothing.
    void set_mesh(std::span<const float2> left, std::span<const float2> right);

    [[nodiscard]] std::string_view name() const override { return "eye mask"; }
    [[nodiscard]] FeatureMask bit() const override { return features::kEyeMask; }
    [[nodiscard]] bool create_pipelines(const TargetFormat& format) override;
    void retain_pipelines(std::span<const TargetFormat> used) override;
    void extract(const Scene& scene, std::span<const CullView> cull, std::uint32_t slot) override;
    void draw_scene(PassContext& pass, const ViewContext& view) const override;

private:
    struct Pipes {
        VkPipeline pipe = VK_NULL_HANDLE;
        void destroy(Gpu& gpu) { gpu.destroy_later(pipe); }
    };

    RenderContext& ctx_;
    VkPipelineLayout layout_ = VK_NULL_HANDLE;
    FormatCache<Pipes> pipes_;
    Buffer vertices_;  // the left eye's, then the right's
    std::array<std::uint32_t, 2> counts_{};
    bool log_share_ = false;  // a new mesh: report it once the eyes' fields of view are known
};

}  // namespace viper::render
