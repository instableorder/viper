// The clouds (features::kClouds, DR-56) of a weather (clouds_weather.hpp): a shell between two
// heights above the ellipsoid, filled with what CloudsAround keeps in boxes around the aircraft.
//
// Once a frame, before the views, that is brought up to where the aircraft, the sun and the weather
// are, and after it "clouds light": what the clouds leave of the light on the ground.
//
// Then over the scene (Feature::add_overlay_passes): its depth is resolved by then, its colour is
// not. Per view, in the multiview path (one pass covers every eye, each ray starting at its own
// eye, ViewData):
//
//   clouds march     clouds near by, ray marched at a fraction of the target's size
//                    (clouds::QualityNumbers::march_scale), early-out at the
//                    resolved depth: radiance and transmittance, and the
//                    distance each ray stopped at (shaders/clouds_near.frag);
//   clouds far       a ninth of the far view, once for all eyes (shaders/clouds_far.glsl),
//                    with the veils of ice over the eye behind its clouds;
//   clouds far keep  and the rest of it from the last frame;
//   clouds tiles     which parts of the picture show any of that (shaders/clouds_tiles.comp);
//   clouds upsample  only there, both up to the target's size, weighted by how
//                    well each march pixel's distance fits the pixel's own
//                    depth, and the veils of ice under the eye, composited into the scene
//                    colour with the alpha (the HUD mask) left alone
//                    (shaders/clouds_upsample.frag+FAR). With MSAA over each sample, or a pixel
//                    that an edge covers in part would show clear sky beside it.
//
// Without a far view (RenderSettings::clouds_far_view, and the best qualities) one march sees all
// clouds, and "clouds smooth" collects far ones over the last frames. There are no veils then.
#pragma once

#include "atmosphere.hpp"
#include "clouds_around.hpp"
#include "clouds_rays.hpp"
#include "context.hpp"
#include "edge_rate.hpp"
#include "feature.hpp"

#include <viper/sim/vec.hpp>

#include <array>
#include <cstdint>
#include <memory>
#include <shared.h>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace viper::render {

class CloudsPass final : public Feature {
public:
    // `places`: clouds::places() if there are none.
    CloudsPass(RenderContext& ctx, Atmosphere& atmosphere, const clouds::Weather& sky,
               std::vector<clouds::Place> places);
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
    void add_overlay_passes(OverlayContext& rc) override;
    // The shade on the ground into a frame set that is not in use (cloud_shade.glsl).
    void write_frame_set(VkDescriptorSet set) const;
    // The march image size of the last view whose images were made (0 when none).
    [[nodiscard]] VkExtent2D march_extent() const noexcept { return last_march_extent_; }
    [[nodiscard]] std::span<const clouds::RayCounts> ray_counts() const noexcept {
        return rays_ ? std::span<const clouds::RayCounts>{rays_->counts()}
                     : std::span<const clouds::RayCounts>{};
    }

    [[nodiscard]] const clouds::Weather& sky() const noexcept { return sky_; }
    // What low clouds are like from place to place; empty if it is the same everywhere.
    [[nodiscard]] std::span<const clouds::Place> places() const noexcept { return places_; }
    // The weather has gone on. Clouds and air follow within some seconds.
    void set_places(std::vector<clouds::Place> places);
    // The light and the far view show this sky as it stays, as long as nothing moves.
    [[nodiscard]] bool settled() const noexcept { return field_->settled() && unsettled_ == 0; }

private:
    struct Pipes {
        VkPipeline march = VK_NULL_HANDLE;  // without a far view
        VkPipeline smooth = VK_NULL_HANDLE;
        VkPipeline upsample = VK_NULL_HANDLE;
        VkPipeline behind = VK_NULL_HANDLE;
        VkPipeline near = VK_NULL_HANDLE;    // with it
        VkPipeline shared = VK_NULL_HANDLE;  // only for a headset
        VkPipeline far = VK_NULL_HANDLE;     // a compute job (shaders/clouds_far.comp)
        VkPipeline far_keep = VK_NULL_HANDLE;
        VkPipeline upsample_far = VK_NULL_HANDLE;
        // The same for samples that show the sky, only with MSAA.
        VkPipeline sky_upsample = VK_NULL_HANDLE;
        VkPipeline sky_upsample_far = VK_NULL_HANDLE;
        [[nodiscard]] std::array<VkPipeline*, 11> all() {
            return {&march,    &smooth,       &upsample,     &behind,          &near, &shared, &far,
                    &far_keep, &upsample_far, &sky_upsample, &sky_upsample_far};
        }
        void destroy(Gpu& gpu) {
            for (VkPipeline* p : all()) {
                gpu.destroy_later(*p);
            }
        }
    };
    // What a view keeps between frames: the march image and the set that reads it.
    struct ViewImages {
        std::string name;
        VkExtent2D target_extent{};
        VkExtent2D march_extent{};
        std::uint32_t views = 0;
        VkImageView depth_view = VK_NULL_HANDLE;
        Image march;   // RGBA16F: radiance rgb (exposed), transmittance
        Image behind;  // the scene without clouds, small and blurred
        VkDescriptorSet behind_set = VK_NULL_HANDLE;
        // Of this frame and the last, by turns (`turn`: this one's).
        std::array<Image, 2> distance;  // RG32F: where each ray stopped, how far away its cloud is
        std::array<Image, 2> smooth;    // the march image, collected and smoothed
        std::size_t turn = 0;
        std::array<Buffer, kFramesInFlight> history{};  // gpu::CloudsHistory
        std::array<std::array<VkDescriptorSet, 2>, kFramesInFlight> sets{};
        // For the march (march_set_layout_).
        std::array<std::array<VkDescriptorSet, 2>, kFramesInFlight> march_sets{};
        // In a headset, what both eyes share of near clouds (shaders/clouds_shared.frag): as
        // `march` and `distance`. And the sets for a far view that reads it.
        VkExtent2D shared_extent{};
        Image shared;
        Image shared_distance;
        std::array<std::array<VkDescriptorSet, 2>, kFramesInFlight> far_march_sets{};
        // The far view (shaders/clouds_far.glsl): the share of it that is marched in a frame, and
        // the whole of this frame and the last, by turns.
        std::uint32_t far_size = 0;  // pixels along each side, 0: none
        Image far_new;
        Image far_new_distance;
        VkDescriptorSet far_new_set = VK_NULL_HANDLE;  // to write them
        std::array<Image, 2> far;
        std::array<Image, 2> far_distance;
        std::array<Buffer, kFramesInFlight> far_block{};  // gpu::CloudsFar
        std::array<std::array<VkDescriptorSet, 2>, kFramesInFlight> far_sets{};
        std::array<std::array<VkDescriptorSet, 2>, kFramesInFlight> final_sets{};  // upsample_far
        // R8UI: where there is cloud in all these images (shaders/clouds_tiles.comp), of this frame
        // and the last.
        std::array<Image, 2> cells;
        std::array<std::array<VkDescriptorSet, 2>, kFramesInFlight> cell_sets{};
        Mat3d far_axes;  // ECEF -> its axes
        double far_half_angle = 0.0;
        sim::Vec3 far_eye;
        std::uint64_t far_frame = 0;  // the last with a far view, 0: none
        std::uint64_t far_turns = 0;
        std::vector<SceneView> last_cameras;  // of the last frame, empty before the first
        std::uint64_t last_frame = 0;
    };

    // How large a view's images are in this frame.
    struct Sizes {
        VkExtent2D march{};
        VkExtent2D shared{};         // 0: the eyes share nothing
        std::uint32_t far_size = 0;  // 0: no far view
        std::vector<Fov> fovs;
        clouds::SharedView shared_view;
    };
    // One step of the march: `pipe` writes `to` and `distance` (the far one its own images), and
    // reads the images of the step before it as `set` says.
    struct March {
        VkPipeline pipe = VK_NULL_HANDLE;
        VkDescriptorSet set = VK_NULL_HANDLE;
        std::vector<Image*> before;
        Image* to = nullptr;
        Image* distance = nullptr;
        std::uint32_t view_mask = 0;
        const void* rate = nullptr;  // EdgeRate::next
        bool counted = false;        // `pipe` is one of the ray inspector's
        gpu::CloudsPush push{};
    };
    // What lays the clouds over the scene.
    struct Last {
        VkPipeline behind = VK_NULL_HANDLE;  // blurs the scene, before that
        VkPipeline pipe = VK_NULL_HANDLE;
        VkPipeline for_sky = VK_NULL_HANDLE;
        VkDescriptorSet set = VK_NULL_HANDLE;
        std::vector<Image*> read;
        std::uint32_t vertices = 3;
    };

    [[nodiscard]] bool create_ground();
    // The view's images, made again if its target or the march scale changed; null (logged) on
    // failure.
    [[nodiscard]] ViewImages* images_for(std::string_view name, ViewTarget& target,
                                         VkExtent2D march_extent, VkExtent2D shared_extent,
                                         std::uint32_t far_size);
    // Of the sizes in it. False if any could not be made.
    [[nodiscard]] bool create_images(ViewImages& v);
    void write_sets(const ViewImages& v, VkImageView scene);
    // Where this view looked from last, for clouds_smooth.frag, and from where it looks now for the
    // next time.
    void write_history(ViewImages& v, std::span<const SceneView> cameras, std::uint32_t slot);
    // Where the far view looks in this frame, for its shaders.
    void write_veils(std::span<gpu::vec4> veils) const;
    void write_far(ViewImages& v, std::span<const SceneView> cameras,
                   const clouds::SharedView& shared, std::uint32_t slot);
    void release(ViewImages& v);
    [[nodiscard]] std::array<float, 4> layer() const;
    void add_shade_pass(PrepareContext& ctx);
    [[nodiscard]] Sizes sizes_for(const OverlayContext& rc,
                                  const clouds::QualityNumbers& quality) const;
    [[nodiscard]] gpu::CloudsPush push_for(const OverlayContext& rc,
                                           const clouds::QualityNumbers& quality,
                                           std::uint32_t march_width) const;
    // What every step of the march reads; `before`: the images of the one before it.
    [[nodiscard]] std::vector<ImageUse> read_by_march(ViewTarget& t, Use use,
                                                      std::span<Image* const> before);
    // The passes of add_overlay_passes, named as at the top.
    void add_march(OverlayContext& rc, std::string_view step, const March& m);
    void add_far_march(OverlayContext& rc, ViewImages& v, const March& m);
    void add_far_keep(OverlayContext& rc, ViewImages& v, VkPipeline pipe,
                      const gpu::CloudsPush& push);
    void add_smooth(OverlayContext& rc, ViewImages& v, VkPipeline pipe,
                    const gpu::CloudsPush& push);
    void add_tiles(OverlayContext& rc, ViewImages& v);
    // With MSAA over each sample of the scene: a pixel that the rim of a ridge or of the cockpit
    // covers in part shows cloud in the rest of it, not the clear sky.
    void add_last_step(OverlayContext& rc, ViewImages& v, const Last& last,
                       const gpu::CloudsPush& push);
    void add_rays_picture(OverlayContext& rc, ViewImages& v, VkPipeline pipe,
                          const gpu::CloudsPush& push);

    RenderContext& ctx_;
    Atmosphere& atmosphere_;
    bool ok_ = false;
    VkExtent2D last_march_extent_{};
    std::uint64_t frame_ = 0;
    RenderSettings settings_;
    clouds::Weather sky_;
    std::vector<clouds::Place> places_;  // for the air: on the way to those below
    std::vector<clouds::Place> next_places_;
    std::unique_ptr<CloudsAround> field_;
    Image sun_depth_;  // of cloud over the ground
    Image shade_;      // what that leaves of the light
    CloudsAround::Now now_{};
    // Frames until the far view may keep what it has: while light is made anew that would be from
    // before, for each pixel from another time, which shows as a grid.
    int unsettled_ = 0;
    VkSampler field_sampler_ = VK_NULL_HANDLE;  // repeats across the ground, not in height
    VkSampler detail_sampler_ = VK_NULL_HANDLE;
    VkSampler nearest_ = VK_NULL_HANDLE;
    VkDescriptorSetLayout march_set_layout_ = VK_NULL_HANDLE;
    VkPipelineLayout march_layout_ = VK_NULL_HANDLE;
    VkDescriptorSetLayout far_set_layout_ = VK_NULL_HANDLE;  // what the far march writes
    VkPipelineLayout far_layout_ = VK_NULL_HANDLE;
    VkDescriptorSetLayout set_layout_ = VK_NULL_HANDLE;
    VkPipelineLayout layout_ = VK_NULL_HANDLE;
    VkDescriptorSetLayout light_set_layout_ = VK_NULL_HANDLE;
    VkPipelineLayout light_layout_ = VK_NULL_HANDLE;
    VkDescriptorSet light_set_ = VK_NULL_HANDLE;
    VkPipeline shade_pipe_ = VK_NULL_HANDLE;
    VkDescriptorSetLayout cell_set_layout_ = VK_NULL_HANDLE;
    VkPipelineLayout cell_layout_ = VK_NULL_HANDLE;
    VkPipeline cell_pipe_ = VK_NULL_HANDLE;
    VkSampler veil_sampler_ = VK_NULL_HANDLE;  // sharp however flat one looks
    FormatCache<Pipes> pipes_;
    std::unique_ptr<CloudsRays> rays_;  // only while a debug view shows them
    EdgeRate march_rate_;               // of the near march, whose image is even in angle
    EdgeRate shared_rate_;
    std::vector<std::unique_ptr<ViewImages>> views_;
};

}  // namespace viper::render
