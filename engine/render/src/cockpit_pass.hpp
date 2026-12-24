// The placeholder cockpit (cockpit.hpp) in the scene pass: the opaque parts,
// the screens with their display images (display_pass.hpp), then the
// combiner glass, blended. A feature (feature.hpp): drawn in views that ask
// for kCockpit, when the scene has a cockpit.
#pragma once

#include "context.hpp"
#include "feature.hpp"
#include "shader_types.hpp"

#include <string>
#include <vector>

namespace viper::render {

class DisplayPass;

class CockpitPass final : public Feature {
public:
    CockpitPass(RenderContext& ctx, const DisplayPass& displays);
    ~CockpitPass() override;

    [[nodiscard]] bool ok() const noexcept { return ok_; }

    [[nodiscard]] std::string_view name() const override { return "cockpit"; }
    [[nodiscard]] FeatureMask bit() const override { return features::kCockpit; }
    [[nodiscard]] bool create_pipelines(const TargetFormat& format) override;
    void retain_pipelines(std::span<const TargetFormat> used) override;
    void extract(const Scene& scene, std::span<const CullView> cull, std::uint32_t slot) override;
    void scene_uses(std::vector<ImageUse>& images, std::vector<BufferAccess>& buffers) override;
    // Opaque parts and the screens (opaque pipeline).
    void draw_scene(PassContext& pass, const ViewContext& view) const override;
    // The combiner glass last of the blended phase: where it is seen, it marks the scene
    // target's alpha for the HUD.
    void draw_blended(PassContext& pass, const ViewContext& view) const override;

private:
    struct Pipes {
        VkPipeline opaque = VK_NULL_HANDLE;
        VkPipeline glass = VK_NULL_HANDLE;
        void destroy(Gpu& gpu) {
            gpu.destroy_later(opaque);
            gpu.destroy_later(glass);
        }
    };
    void draw(PassContext& ctx, VkDescriptorSet frame_set, VkPipeline pipe, std::uint32_t first,
              std::uint32_t count, const gpu::CockpitPush& push) const;

    struct Screen {
        std::string display;
        std::uint32_t first = 0;  // vertex
        gpu::CockpitPush push{-1, 0.0F, 0.0F, 0.0F};
    };

    RenderContext& ctx_;
    const DisplayPass& displays_;
    bool ok_ = false;
    bool visible_ = false;  // the scene has a cockpit this frame
    Buffer vertices_;
    std::uint32_t opaque_count_ = 0;
    std::uint32_t glass_count_ = 0;
    std::uint32_t screens_first_ = 0;  // vertex
    std::vector<Screen> screens_;
    // An empty set 1: the material table (set 2) needs one under it.
    VkDescriptorSetLayout set_layout_ = VK_NULL_HANDLE;
    VkDescriptorSet set_ = VK_NULL_HANDLE;
    VkPipelineLayout layout_ = VK_NULL_HANDLE;
    FormatCache<Pipes> pipes_;
};

}  // namespace viper::render
