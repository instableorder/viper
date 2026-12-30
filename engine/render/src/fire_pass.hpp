// Fires on the ground and their smoke (features::kFires, Scene::fires): each a volume, marched
// along every ray through the boxes around it (fires::Boxes, shaders/fire.frag, fire_shape.h), the
// farthest fire first.
//
// Smoke leaves no depth. Clouds are laid over the scene up to the solid surface on each ray, so
// they would cover smoke before them, too. But this smoke ends where clouds begin: to an eye under
// their base they are all behind it, and it is drawn after them (add_overlay_passes). To an eye
// higher up they are all before it, and it is drawn first (draw_blended).
#pragma once

#include "atmosphere.hpp"
#include "context.hpp"
#include "feature.hpp"

#include <viper/render/clouds_weather.hpp>
#include <viper/sim/vec.hpp>

#include <array>
#include <cstdint>
#include <span>
#include <string_view>
#include <vector>

namespace viper::render {

class FirePass final : public Feature {
public:
    FirePass(RenderContext& ctx, Atmosphere& atmosphere);
    ~FirePass() override;

    [[nodiscard]] bool ok() const noexcept { return ok_; }

    [[nodiscard]] std::string_view name() const override { return "fires"; }
    [[nodiscard]] FeatureMask bit() const override { return features::kFires; }
    [[nodiscard]] bool create_pipelines(const TargetFormat& format) override;
    void retain_pipelines(std::span<const TargetFormat> used) override;
    // The clouds this frame draws, before extract(). Null: none. `places`: CloudsPass::places().
    void set_sky(const clouds::Weather* sky, std::span<const clouds::Place> places) noexcept {
        sky_ = sky;
        places_ = places;
    }
    void extract(const Scene& scene, std::span<const CullView> cull, std::uint32_t slot) override;
    void scene_uses(std::vector<ImageUse>& images, std::vector<BufferAccess>& buffers) override;
    void draw_blended(PassContext& pass, const ViewContext& view) const override;
    void add_overlay_passes(OverlayContext& overlay) override;

private:
    struct Pipes {
        VkPipeline in_scene = VK_NULL_HANDLE;
        VkPipeline over_scene = VK_NULL_HANDLE;  // without the scene pass' velocity target
        void destroy(Gpu& gpu) {
            gpu.destroy_later(in_scene);
            gpu.destroy_later(over_scene);
        }
    };
    struct Item {
        sim::Vec3 position;
        std::int32_t fire = 0;  // in this frame's buffer
    };

    [[nodiscard]] bool upload_noise();
    void draw(PassContext& pass, VkDescriptorSet frame_set, std::uint32_t slot, VkPipeline pipe,
              const sim::Vec3& ref_eye, const std::vector<Item>& items) const;

    RenderContext& ctx_;
    Atmosphere& atmosphere_;
    bool ok_ = false;
    const clouds::Weather* sky_ = nullptr;
    std::span<const clouds::Place> places_;
    std::vector<Item> before_clouds_;
    std::vector<Item> after_clouds_;
    std::array<Buffer, kFramesInFlight> fires_{};  // gpu::Fire
    Image noise_;
    VkSampler sampler_ = VK_NULL_HANDLE;
    VkDescriptorSetLayout set_layout_ = VK_NULL_HANDLE;
    VkPipelineLayout layout_ = VK_NULL_HANDLE;
    std::array<VkDescriptorSet, kFramesInFlight> sets_{};
    FormatCache<Pipes> pipes_;
};

}  // namespace viper::render
