// The cloud layer (features::kClouds, DR-56, visual-fidelity slice PR 2): one
// hand-set layer, a shell between two heights above the ellipsoid, marched
// through a baked noise volume.
//
// A client of the post-resolve hook (Feature::add_resolved_passes): the scene
// pass and its resolve are done, so the resolved depth exists and the colour
// is the scene's. Two passes per view, in the multiview path (one pass covers
// every eye, each ray starting at its own eye, ViewData):
//
//   clouds march     the layer, ray marched at a fraction of the target's size
//                    (RenderSettings::clouds_march_scale), early-out at the
//                    resolved depth: radiance and transmittance, and the
//                    distance each ray stopped at (shaders/clouds_march.glsl);
//   clouds upsample  the march image up to the target's size, weighted by how
//                    well each march pixel's distance fits the pixel's own
//                    depth, composited into the scene colour with the alpha
//                    (the HUD mask) left alone (shaders/clouds_upsample.frag).
//
// The march image (two textures) is the only thing between them. A temporal
// accumulation (decision 1 of the slice defers it) would be a third pass that
// reads the march image and history and writes the image the upsample reads:
// neither existing pass changes.
//
// Noise and dither are anchored to the ECEF axes through eye pieces (the
// integer metre exact, the float remainder rounded)
// (include/viper/render/clouds.hpp), so the clouds do not swim as the eye
// moves.
#pragma once

#include "atmosphere.hpp"
#include "context.hpp"
#include "feature.hpp"

#include <array>
#include <cstdint>
#include <memory>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace viper::render {

class CloudsPass final : public Feature {
public:
    CloudsPass(RenderContext& ctx, Atmosphere& atmosphere);
    ~CloudsPass() override;

    // The noise volume is baked and uploaded; false (logged) if not.
    [[nodiscard]] bool ok() const noexcept { return ok_; }

    [[nodiscard]] std::string_view name() const override { return "clouds"; }
    [[nodiscard]] FeatureMask bit() const override { return features::kClouds; }
    [[nodiscard]] bool create_pipelines(const TargetFormat& format) override;
    void retain_pipelines(std::span<const TargetFormat> used) override;
    void extract(const Scene& scene, std::span<const CullView> cull, std::uint32_t slot) override;
    void add_resolved_passes(ResolvedContext& resolved) override;
    // The march image size of the last view whose images were made (0 when none).
    [[nodiscard]] VkExtent2D march_extent() const noexcept { return last_march_extent_; }

private:
    struct Pipes {
        VkPipeline march_crude = VK_NULL_HANDLE;
        VkPipeline march_target = VK_NULL_HANDLE;
        VkPipeline upsample = VK_NULL_HANDLE;
        void destroy(Gpu& gpu) {
            gpu.destroy_later(march_crude);
            gpu.destroy_later(march_target);
            gpu.destroy_later(upsample);
        }
    };
    // What a view keeps between frames: the march image and the set that reads them.
    struct ViewImages {
        std::string name;
        VkExtent2D target_extent{};
        VkExtent2D march_extent{};
        std::uint32_t views = 0;
        VkImageView depth_view = VK_NULL_HANDLE;
        Image march;     // RGBA16F: radiance rgb (exposed), transmittance
        Image distance;  // R32F: where each ray stopped
        VkDescriptorSet set = VK_NULL_HANDLE;
    };

    [[nodiscard]] bool upload_noise();
    // The view's images, made again if its target or the march scale changed; null (logged) on
    // failure.
    [[nodiscard]] ViewImages* images_for(std::string_view name, ViewTarget& target,
                                         VkExtent2D march_extent);
    void release(ViewImages& v);

    RenderContext& ctx_;
    Atmosphere& atmosphere_;
    bool ok_ = false;
    VkExtent2D last_march_extent_{};
    RenderSettings settings_;
    Image noise_;
    VkSampler repeat_ = VK_NULL_HANDLE;
    VkSampler nearest_ = VK_NULL_HANDLE;
    VkDescriptorSetLayout set_layout_ = VK_NULL_HANDLE;
    VkPipelineLayout layout_ = VK_NULL_HANDLE;
    FormatCache<Pipes> pipes_;
    std::vector<std::unique_ptr<ViewImages>> views_;
};

}  // namespace viper::render
