// The cloud layer (features::kClouds, DR-56, visual-fidelity slice): one layer, a shell between two
// heights above the ellipsoid, filled with a field of clouds that repeats and is generated at start
// (include/viper/render/clouds_field.hpp).
//
// Once a frame, before the views: the light in the field, two volumes that repeat with it, so they
// need nothing of the aircraft. "clouds light" renews one layer of one of them, as long as the sun
// moves, and all of them when it jumps or the coverage changes (shaders/clouds_sun.comp,
// clouds_open.comp). "clouds map" uploads the map of a new coverage.
//
// Then a client of the post-resolve hook (Feature::add_resolved_passes): the scene
// pass and its resolve are done, so the resolved depth exists and the colour
// is the scene's. Three passes per view, in the multiview path (one pass covers
// every eye, each ray starting at its own eye, ViewData):
//
//   clouds march     the layer, ray marched at a fraction of the target's size
//                    (clouds::QualityNumbers::march_scale), early-out at the
//                    resolved depth: radiance and transmittance, and the
//                    distance each ray stopped at (shaders/clouds_march.frag);
//   clouds smooth    the march image, each pixel mixed with its neighbours, against flicker
//                    (shaders/clouds_smooth.frag);
//   clouds upsample  that image up to the target's size, weighted by how
//                    well each march pixel's distance fits the pixel's own
//                    depth, composited into the scene colour with the alpha
//                    (the HUD mask) left alone (shaders/clouds_upsample.frag).
#pragma once

#include "atmosphere.hpp"
#include "clouds_lab.hpp"
#include "clouds_weather_pass.hpp"
#include "context.hpp"
#include "feature.hpp"

#include <viper/render/clouds_field.hpp>
#include <viper/sim/vec.hpp>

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
    CloudsPass(RenderContext& ctx, Atmosphere& atmosphere, const clouds::FieldStyle& style);
    ~CloudsPass() override;

    // The field is made and uploaded; false (logged) if not.
    [[nodiscard]] bool ok() const noexcept { return ok_; }

    [[nodiscard]] std::string_view name() const override { return "clouds"; }
    [[nodiscard]] FeatureMask bit() const override { return features::kClouds; }
    [[nodiscard]] bool create_pipelines(const TargetFormat& format) override;
    void retain_pipelines(std::span<const TargetFormat> used) override;
    void extract(const Scene& scene, std::span<const CullView> cull, std::uint32_t slot) override;
    void prepare(PrepareContext& ctx) override;
    void scene_uses(std::vector<ImageUse>& images, std::vector<BufferAccess>& buffers) override;
    void add_resolved_passes(ResolvedContext& resolved) override;
    // The shade on the ground into a frame set that is not in use (cloud_shade.glsl).
    void write_frame_set(VkDescriptorSet set) const;
    // The march image size of the last view whose images were made (0 when none).
    [[nodiscard]] VkExtent2D march_extent() const noexcept { return last_march_extent_; }

    [[nodiscard]] const clouds::FieldStyle& style() const noexcept { return field_.style(); }
    [[nodiscard]] double greatest_coverage() const noexcept {
        return weather_ ? 1.0 : field_.greatest_coverage();
    }

private:
    struct Pipes {
        VkPipeline march = VK_NULL_HANDLE;
        // With layered clouds: those in front of the cumulus, it, and those behind.
        VkPipeline before = VK_NULL_HANDLE;
        VkPipeline march_after = VK_NULL_HANDLE;
        VkPipeline behind = VK_NULL_HANDLE;
        // With the far view: it, what is kept of it, and the eyes' own cumulus in front of it,
        // alone and with layered clouds.
        VkPipeline far = VK_NULL_HANDLE;
        VkPipeline far_keep = VK_NULL_HANDLE;
        VkPipeline near = VK_NULL_HANDLE;
        VkPipeline near_after = VK_NULL_HANDLE;
        VkPipeline far_and_behind = VK_NULL_HANDLE;  // lays it and the sheets behind them
        VkPipeline smooth = VK_NULL_HANDLE;
        VkPipeline upsample = VK_NULL_HANDLE;
        VkPipeline upsample_far = VK_NULL_HANDLE;  // and the far view behind
        void destroy(Gpu& gpu) {
            gpu.destroy_later(march);
            gpu.destroy_later(before);
            gpu.destroy_later(march_after);
            gpu.destroy_later(behind);
            gpu.destroy_later(far);
            gpu.destroy_later(far_keep);
            gpu.destroy_later(near);
            gpu.destroy_later(near_after);
            gpu.destroy_later(far_and_behind);
            gpu.destroy_later(smooth);
            gpu.destroy_later(upsample);
            gpu.destroy_later(upsample_far);
        }
    };
    // What a view keeps between frames: the march image and the set that reads it.
    struct ViewImages {
        std::string name;
        VkExtent2D target_extent{};
        VkExtent2D march_extent{};
        std::uint32_t views = 0;
        VkImageView depth_view = VK_NULL_HANDLE;
        Image march;  // RGBA16F: radiance rgb (exposed), transmittance
        // Of this frame and the last, by turns (`turn`: this one's).
        std::array<Image, 2> distance;  // RG32F: where each ray stopped, how far away its cloud is
        std::array<Image, 2> smooth;    // the march image, collected and smoothed
        Image between;                  // as distance, from the cumulus to the sheets behind it
        std::size_t turn = 0;
        std::array<Buffer, kFramesInFlight> history{};  // gpu::CloudsHistory
        std::array<std::array<VkDescriptorSet, 2>, kFramesInFlight> sets{};
        // For the march (march_set_layout_), and for the sheets behind the cumulus, which read what
        // the cumulus wrote.
        std::array<std::array<VkDescriptorSet, 2>, kFramesInFlight> march_sets{};
        std::array<std::array<VkDescriptorSet, 2>, kFramesInFlight> behind_sets{};
        // The far view (shaders/clouds_far.glsl): the share of it that is marched in a frame, and
        // the whole of this frame and the last, by turns.
        std::uint32_t far_size = 0;  // pixels along each side, 0: none
        Image far_new;
        Image far_new_distance;
        std::array<Image, 2> far;
        std::array<Image, 2> far_distance;
        std::array<Buffer, kFramesInFlight> far_block{};  // gpu::CloudsFar
        std::array<std::array<VkDescriptorSet, 2>, kFramesInFlight> far_sets{};
        std::array<std::array<VkDescriptorSet, 2>, kFramesInFlight> final_sets{};  // upsample_far
        Mat3d far_axes;  // ECEF -> its axes
        double far_half_angle = 0.0;
        sim::Vec3 far_eye;
        std::uint64_t far_frame = 0;  // the last with a far view, 0: none
        std::uint64_t far_turns = 0;
        std::vector<SceneView> last_cameras;  // of the last frame, empty before the first
        std::uint64_t last_frame = 0;
    };

    // What the march reads: the field's own volumes, or those that stand in for them.
    struct Volumes {
        Image* shape;
        Image* detail;
        Image* open;
        Image* sun;
        Image* lanes;
        std::string_view variant;  // of the march's shaders
    };
    [[nodiscard]] Volumes volumes() noexcept;
    [[nodiscard]] bool create_field();
    [[nodiscard]] bool create_light();
    // The view's images, made again if its target or the march scale changed; null (logged) on
    // failure.
    [[nodiscard]] ViewImages* images_for(std::string_view name, ViewTarget& target,
                                         VkExtent2D march_extent, std::uint32_t far_size);
    // Where this view looked from last, for clouds_smooth.frag, and from where it looks now for the
    // next time.
    void write_history(ViewImages& v, std::span<const SceneView> cameras, std::uint32_t slot);
    // Where the far view looks in this frame, for its shaders.
    void write_veils(std::span<gpu::vec4> veils) const;
    void write_far(ViewImages& v, std::span<const SceneView> cameras, std::uint32_t slot);
    void release(ViewImages& v);
    [[nodiscard]] std::array<float, 4> layer() const;
    void add_map_pass(PrepareContext& ctx);
    void add_sun_pass(PrepareContext& ctx, std::uint32_t layer_index);
    void add_open_pass(PrepareContext& ctx, std::uint32_t first, std::uint32_t count);
    void add_shade_pass(PrepareContext& ctx);

    RenderContext& ctx_;
    Atmosphere& atmosphere_;
    bool ok_ = false;
    VkExtent2D last_march_extent_{};
    std::uint64_t frame_ = 0;
    RenderSettings settings_;
    clouds::CloudField field_;
    double coverage_ = 0.0;  // the map's
    Image shape_;
    Image map_;
    Image lanes_;
    Image detail_;
    Image sun_depth_;
    Image openness_;
    Image shade_;
    std::unique_ptr<CloudsLab> lab_;          // EXPERIMENT: in place of the field, if asked for
    std::unique_ptr<CloudsWeather> weather_;  // in place of the field, if asked for
    clouds::SheetAmounts shaded_by_{};        // the sheets in it
    // The light volumes: the sun they were last lit by, and the next layer to renew, first the
    // sun's from the top down, then the openness.
    sim::Vec3 sun_;
    float3 field_sun_;  // clouds::field_sun
    sim::Vec3 lit_by_;
    bool lit_ = false;
    // Frames until the far view may keep what it has: while light is made anew that would be from
    // before, for each pixel from another time, which shows as a grid.
    int unsettled_ = 0;
    std::uint32_t next_layer_ = 0;
    VkSampler field_sampler_ = VK_NULL_HANDLE;  // repeats across the ground, not in height
    VkSampler detail_sampler_ = VK_NULL_HANDLE;
    VkSampler nearest_ = VK_NULL_HANDLE;
    VkDescriptorSetLayout march_set_layout_ = VK_NULL_HANDLE;
    VkPipelineLayout march_layout_ = VK_NULL_HANDLE;
    VkDescriptorSetLayout set_layout_ = VK_NULL_HANDLE;
    VkPipelineLayout layout_ = VK_NULL_HANDLE;
    VkDescriptorSetLayout light_set_layout_ = VK_NULL_HANDLE;
    VkPipelineLayout light_layout_ = VK_NULL_HANDLE;
    VkDescriptorSet light_set_ = VK_NULL_HANDLE;
    VkPipeline sun_pipe_ = VK_NULL_HANDLE;
    VkPipeline open_pipe_ = VK_NULL_HANDLE;
    VkPipeline shade_pipe_ = VK_NULL_HANDLE;
    VkSampler veil_sampler_ =
        VK_NULL_HANDLE;  // for the weather's veils, sharp however flat one looks
    FormatCache<Pipes> pipes_;
    std::vector<std::unique_ptr<ViewImages>> views_;
};

}  // namespace viper::render
