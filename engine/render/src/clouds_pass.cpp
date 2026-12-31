#include "clouds_pass.hpp"

#include "clouds_around.hpp"
#include "clouds_weather_pass.hpp"
#include "shader_types.hpp"

#include <viper/core/log.hpp>
#include <viper/render/clouds.hpp>
#include <viper/sim/geo.hpp>

#include <algorithm>
#include <array>
#include <cstring>
#include <format>
#include <span>
#include <string>
#include <string_view>
#include <utility>

namespace viper::render {

namespace {

constexpr VkFormat kMarchFormat = VK_FORMAT_R16G16B16A16_SFLOAT;
constexpr VkFormat kDistanceFormat = VK_FORMAT_R32G32_SFLOAT;
constexpr VkColorComponentFlags kRgb =
    VK_COLOR_COMPONENT_R_BIT | VK_COLOR_COMPONENT_G_BIT | VK_COLOR_COMPONENT_B_BIT;

static_assert(sizeof(gpu::CloudsPush) <= kPushBytes && sizeof(gpu::CloudLightPush) <= kPushBytes);

// In so many frames each pixel of the far view is marched once.
constexpr int kFarTurns = VIPER_CLOUDS_FAR_APART * VIPER_CLOUDS_FAR_APART;

// What clouds are laid over: with MSAA its samples, which are averaged after that.
Image& scene_of(ViewTarget& target) {
    return target.multisampled() ? target.msaa : target.color;
}

VkSampler make_sampler(VkDevice device, VkFilter filter, VkSamplerAddressMode across,
                       VkSamplerAddressMode up, const char* what, float aslant = 1.0F) {
    VkSamplerCreateInfo sci{};
    sci.sType = VK_STRUCTURE_TYPE_SAMPLER_CREATE_INFO;
    sci.magFilter = filter;
    sci.minFilter = filter;
    sci.mipmapMode =
        filter == VK_FILTER_LINEAR ? VK_SAMPLER_MIPMAP_MODE_LINEAR : VK_SAMPLER_MIPMAP_MODE_NEAREST;
    sci.addressModeU = across;
    sci.addressModeV = across;
    sci.addressModeW = up;
    sci.maxLod = VK_LOD_CLAMP_NONE;
    sci.anisotropyEnable = aslant > 1.0F ? VK_TRUE : VK_FALSE;
    sci.maxAnisotropy = std::min(aslant, 16.0F);
    VkSampler s = VK_NULL_HANDLE;
    return vk_ok(vkCreateSampler(device, &sci, nullptr, &s), what) ? s : VK_NULL_HANDLE;
}

ImageDesc volume(VkFormat format, std::uint32_t size, std::uint32_t layers,
                 VkImageUsageFlags usage) {
    ImageDesc d;
    d.format = format;
    d.extent = {size, size, layers};
    d.type = VK_IMAGE_TYPE_3D;
    d.view_type = VK_IMAGE_VIEW_TYPE_3D;
    d.usage = VK_IMAGE_USAGE_SAMPLED_BIT | usage;
    return d;
}

void set_viewport(VkCommandBuffer cmd, VkExtent2D extent) {
    const VkViewport vp{
        0.0F, 0.0F, static_cast<float>(extent.width), static_cast<float>(extent.height),
        0.0F, 1.0F};
    const VkRect2D sc{{0, 0}, extent};
    vkCmdSetViewport(cmd, 0, 1, &vp);
    vkCmdSetScissor(cmd, 0, 1, &sc);
}

}  // namespace

// Set 1 of the march: 0 field, 1 soft cloud, 2 the smallest eddies, 4 openness, 5 depth to the sun,
// 6 the scene's depth, 7 the image and 8 the distances of the step before, 10 clear air, 11 where
// the far view looks, 12 the veils. Of what comes after it: 7 the march image (linear), 8 its
// distances, 9 the smoothed image, 11 where the last frame looked from, 12 its smoothed image, 13
// its distances; the same for what is kept of the far view, with its images; for the last step 12
// the veils and 16 where there is cloud.
CloudsPass::CloudsPass(RenderContext& ctx, Atmosphere& atmosphere, const clouds::Weather& sky,
                       std::vector<clouds::Place> places)
    : ctx_(ctx),
      atmosphere_(atmosphere),
      sky_(sky),
      places_(std::move(places)),
      march_rate_(ctx.gpu()),
      shared_rate_(ctx.gpu()) {
    if (places_.empty() && (sky_.around || sky_.closing >= 0.0F)) {
        places_ = clouds::places(sky_);
    }
    if (!ctx_.gpu().storage_image_extended()) {
        VIPER_LOG_ERROR("render",
                        "clouds: the GPU cannot write the light volumes "
                        "(shaderStorageImageExtendedFormats)");
        return;
    }
    constexpr VkDescriptorType kTexture = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
    const auto textures = [](std::initializer_list<std::uint32_t> at, VkShaderStageFlags stages) {
        std::vector<BindingDesc> bindings;
        for (const std::uint32_t b : at) {
            bindings.push_back({b, kTexture, stages});
        }
        return bindings;
    };
    constexpr VkShaderStageFlags kGraphics =
        VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT;
    constexpr VkShaderStageFlags kMarching =
        VK_SHADER_STAGE_FRAGMENT_BIT | VK_SHADER_STAGE_COMPUTE_BIT;
    // Sets of their own for the march and for what comes after it: with 14 bindings in one, used or
    // not, the march took 8 % longer (RTX 5090, driver 620.85).
    std::vector<BindingDesc> march = textures({0, 1, 2, 4, 5, 6, 7, 8, 10, 12}, kMarching);
    march.push_back({11, VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER, kMarching});
    march_set_layout_ = create_set_layout(ctx_.gpu(), march);
    march_layout_ = ctx_.pipeline_layout(march_set_layout_);
    const BindingDesc written[] = {
        {0, VK_DESCRIPTOR_TYPE_STORAGE_IMAGE, VK_SHADER_STAGE_COMPUTE_BIT},
        {1, VK_DESCRIPTOR_TYPE_STORAGE_IMAGE, VK_SHADER_STAGE_COMPUTE_BIT}};
    far_set_layout_ = create_set_layout(ctx_.gpu(), written);
    const VkDescriptorSetLayout for_far[] = {ctx_.frame_layout(), march_set_layout_,
                                             far_set_layout_};
    far_layout_ = create_pipeline_layout(ctx_.gpu(), for_far, kPushBytes);
    std::vector<BindingDesc> bindings = textures({6, 7, 8, 9, 10, 12, 13, 14, 15, 16}, kGraphics);
    bindings.push_back({11, VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER, kGraphics});
    set_layout_ = create_set_layout(ctx_.gpu(), bindings);
    layout_ = ctx_.pipeline_layout(set_layout_);
    constexpr VkShaderStageFlags kCompute = VK_SHADER_STAGE_COMPUTE_BIT;
    const BindingDesc light[] = {{5, kTexture, kCompute},
                                 {6, VK_DESCRIPTOR_TYPE_STORAGE_IMAGE, kCompute},
                                 {7, kTexture, kCompute}};
    light_set_layout_ = create_set_layout(ctx_.gpu(), light);
    light_layout_ = ctx_.pipeline_layout(light_set_layout_);
    std::vector<BindingDesc> cells = textures({0, 1, 2, 3}, kCompute);
    cells.push_back({4, VK_DESCRIPTOR_TYPE_STORAGE_IMAGE, kCompute});
    cells.push_back({11, VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER, kCompute});
    cell_set_layout_ = create_set_layout(ctx_.gpu(), cells);
    cell_layout_ = ctx_.pipeline_layout(cell_set_layout_);
    cell_pipe_ = create_compute_pipeline(ctx_.gpu(), "clouds_tiles.comp", cell_layout_);
    constexpr VkSamplerAddressMode kRepeat = VK_SAMPLER_ADDRESS_MODE_REPEAT;
    constexpr VkSamplerAddressMode kEdge = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
    const VkDevice d = ctx_.device();
    field_sampler_ = make_sampler(d, VK_FILTER_LINEAR, kRepeat, kEdge, "vkCreateSampler (clouds)");
    detail_sampler_ =
        make_sampler(d, VK_FILTER_LINEAR, kRepeat, kRepeat, "vkCreateSampler (cloud detail)");
    nearest_ = make_sampler(d, VK_FILTER_NEAREST, kEdge, kEdge, "vkCreateSampler (clouds march)");
    veil_sampler_ = make_sampler(d, VK_FILTER_LINEAR, kRepeat, kEdge, "vkCreateSampler (veils)",
                                 ctx_.gpu().limits().maxSamplerAnisotropy);
    if (march_set_layout_ == VK_NULL_HANDLE || march_layout_ == VK_NULL_HANDLE ||
        far_set_layout_ == VK_NULL_HANDLE || far_layout_ == VK_NULL_HANDLE ||
        set_layout_ == VK_NULL_HANDLE || layout_ == VK_NULL_HANDLE ||
        light_set_layout_ == VK_NULL_HANDLE || light_layout_ == VK_NULL_HANDLE ||
        cell_set_layout_ == VK_NULL_HANDLE || cell_layout_ == VK_NULL_HANDLE ||
        cell_pipe_ == VK_NULL_HANDLE || field_sampler_ == VK_NULL_HANDLE ||
        detail_sampler_ == VK_NULL_HANDLE || nearest_ == VK_NULL_HANDLE ||
        veil_sampler_ == VK_NULL_HANDLE) {
        return;
    }
    if (sky_.around) {
        field_ = std::make_unique<CloudsAround>(ctx_, sky_, places_, field_sampler_);
    } else {
        field_ = std::make_unique<CloudsWeather>(ctx_, sky_, field_sampler_);
    }
    ok_ = field_->ok() && create_ground();
}

CloudsPass::~CloudsPass() {
    field_.reset();
    rays_.reset();
    Gpu& g = ctx_.gpu();
    pipes_.destroy_all(g);
    for (auto& v : views_) {
        release(*v);
    }
    g.destroy_later(sun_depth_);
    g.destroy_later(shade_);
    g.destroy_later(shade_pipe_);
    g.destroy_later(cell_pipe_);
    const VkDevice d = ctx_.device();
    destroy_layout(d, far_layout_);
    destroy_layout(d, far_set_layout_);
    destroy_layout(d, march_layout_);
    destroy_layout(d, march_set_layout_);
    destroy_layout(d, layout_);
    destroy_layout(d, set_layout_);
    destroy_layout(d, light_layout_);
    destroy_layout(d, light_set_layout_);
    destroy_layout(d, cell_layout_);
    destroy_layout(d, cell_set_layout_);
    for (VkSampler* s : {&field_sampler_, &detail_sampler_, &nearest_, &veil_sampler_}) {
        if (*s != VK_NULL_HANDLE) {
            vkDestroySampler(d, *s, nullptr);
        }
    }
}

bool CloudsPass::create_ground() {
    Gpu& g = ctx_.gpu();
    constexpr VkImageUsageFlags kWritten = VK_IMAGE_USAGE_STORAGE_BIT;
    const std::array<int, 2> ground = field_->ground_size();
    const auto size = static_cast<std::uint32_t>(ground[0]);
    const auto maps = static_cast<std::uint32_t>(ground[1]);
    const auto map = [&g, size, maps](VkFormat format, std::string_view name) {
        return g.create_image(volume(format, size, maps, kWritten), name);
    };
    sun_depth_ = map(VK_FORMAT_R16_SFLOAT, "cloud sun depth");
    shade_ = map(VK_FORMAT_R8G8B8A8_UNORM, "cloud shade");
    light_set_ = ctx_.allocate(light_set_layout_);
    shade_pipe_ = create_compute_pipeline(g, "clouds_shade.comp", light_layout_);
    if (sun_depth_.image == VK_NULL_HANDLE || shade_.image == VK_NULL_HANDLE ||
        light_set_ == VK_NULL_HANDLE || shade_pipe_ == VK_NULL_HANDLE) {
        VIPER_LOG_ERROR("render", "clouds: cannot create the maps of light on the ground");
        return false;
    }
    // Ready before the first frame: filled in the same submission as their first transition, the
    // lower layers of the sun's depth stayed empty (RTX 5090, driver 620.85).
    g.submit_now([&](VkCommandBuffer cmd) {
        for (const Image* i : {&sun_depth_, &shade_}) {
            image_barrier(cmd, i->image, VK_IMAGE_ASPECT_COLOR_BIT, VK_IMAGE_LAYOUT_UNDEFINED,
                          VK_IMAGE_LAYOUT_GENERAL, VK_PIPELINE_STAGE_2_NONE, VK_ACCESS_2_NONE,
                          VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
                          VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT);
        }
    });
    for (Image* i : {&sun_depth_, &shade_}) {
        i->layout = VK_IMAGE_LAYOUT_GENERAL;
        i->stage = VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT;
        i->access = VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT;
    }
    constexpr VkDescriptorType kTexture = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
    constexpr VkImageLayout kRead = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
    DescriptorWriter()
        .image(5, kTexture, sun_depth_.view, kRead, field_sampler_)
        .image(6, VK_DESCRIPTOR_TYPE_STORAGE_IMAGE, shade_.view, VK_IMAGE_LAYOUT_GENERAL)
        .image(7, kTexture, field_->veils.view, kRead, veil_sampler_)
        .write(ctx_.device(), light_set_);
    return true;
}

bool CloudsPass::create_pipelines(const TargetFormat& format) {
    if (!ok_ || pipes_.contains(format)) {
        return ok_;
    }
    Pipes p;
    GraphicsPipelineDesc d;
    d.vertex = "clouds_march.vert";
    d.layout = march_layout_;
    d.cull = VK_CULL_MODE_NONE;
    d.depth_test = false;
    d.depth_write = false;
    d.view_mask = format.view_mask();
    d.color_formats = {kMarchFormat, kDistanceFormat};
    // Known when they are built: with all ways in one shader the skies without shapes took a tenth
    // longer.
    const std::string_view kind = field_->boxes()    ? "+CLOUD_SHAPES+CLOUD_BOXES"
                                  : field_->shapes() ? "+CLOUD_SHAPES"
                                  : field_->glows()  ? "+CLOUD_GLOWS"
                                                     : "";
    const auto of_this_kind = [&](std::string_view fragment) {
        const std::string name = std::format("{}{}", fragment, kind);
        d.fragment = name;
        return create_graphics_pipeline(ctx_.gpu(), d);
    };
    p.march = of_this_kind("clouds_march.frag");
    const bool headset = format.views > 1;
    p.near = of_this_kind(headset ? "clouds_near.frag+SHARED" : "clouds_near.frag");
    if (headset) {
        d.view_mask = 1;  // one picture, shaded as coarsely at its edge as those of the eyes
        p.shared = of_this_kind("clouds_shared.frag");
    }
    d.view_mask = 0;
    p.far = create_compute_pipeline(
        ctx_.gpu(), std::format("clouds_far.comp{}{}", headset ? "+SHARED" : "", kind),
        far_layout_);
    d.vertex = "fullscreen.vert";
    d.layout = layout_;
    d.fragment = "clouds_far_keep.frag";
    p.far_keep = create_graphics_pipeline(ctx_.gpu(), d);
    d.view_mask = format.view_mask();
    d.color_formats = {kMarchFormat};
    d.fragment = "clouds_smooth.frag";
    p.smooth = create_graphics_pipeline(ctx_.gpu(), d);
    d.fragment = format.samples != VK_SAMPLE_COUNT_1_BIT ? "clouds_behind.frag+SAMPLES"
                                                         : "clouds_behind.frag";
    p.behind = create_graphics_pipeline(ctx_.gpu(), d);
    // Over the scene colour: radiance + scene * transmittance (the shader writes 1 - transmittance
    // as alpha, premultiplied blend), colour channels only so the scene's alpha, the HUD mask,
    // stays.
    d.fragment = "clouds_upsample.frag";
    d.color_formats = {format.color};
    d.blend = GraphicsPipelineDesc::Blend::Premultiplied;
    d.write_masks = {kRgb};
    d.samples = format.samples;
    const bool samples = format.samples != VK_SAMPLE_COUNT_1_BIT;
    if (samples) {
        // The triangle lies infinitely far away, as the sky does: this draws where anything is
        // nearer.
        d.depth_test = true;
        d.depth_format = format.depth;
        d.depth_compare = VK_COMPARE_OP_LESS;
    }
    const std::string_view tiles = headset ? "clouds_tiles.vert+SHARED" : "clouds_tiles.vert";
    p.upsample = create_graphics_pipeline(ctx_.gpu(), d);
    d.vertex = tiles;
    d.fragment = headset ? "clouds_upsample.frag+FAR+SHARED" : "clouds_upsample.frag+FAR";
    p.upsample_far = create_graphics_pipeline(ctx_.gpu(), d);
    if (samples) {
        d.depth_compare = VK_COMPARE_OP_EQUAL;
        d.vertex = "fullscreen.vert";
        d.fragment = "clouds_upsample.frag+SKY";
        p.sky_upsample = create_graphics_pipeline(ctx_.gpu(), d);
        d.vertex = tiles;
        d.fragment =
            headset ? "clouds_upsample.frag+FAR+SHARED+SKY" : "clouds_upsample.frag+FAR+SKY";
        p.sky_upsample_far = create_graphics_pipeline(ctx_.gpu(), d);
    }
    const auto all = p.all();
    const bool built = std::all_of(all.begin(), all.end(), [&](const VkPipeline* q) {
        const bool for_sky = q == &p.sky_upsample || q == &p.sky_upsample_far;
        return *q != VK_NULL_HANDLE || (for_sky && !samples) || (q == &p.shared && !headset);
    });
    pipes_.add(format, p);
    return built;
}

void CloudsPass::retain_pipelines(std::span<const TargetFormat> used) {
    pipes_.retain(ctx_.gpu(), used);
    if (rays_) {
        rays_->retain_pipelines(used);
    }
}

void CloudsPass::extract(const Scene& scene, std::span<const CullView> /*cull*/,
                         std::uint32_t /*slot*/) {
    settings_ = scene.settings;
    now_.sun = sim::normalized(scene.sun_dir);
    if (!scene.views.empty()) {
        const sim::geo::Geodetic at = sim::geo::to_geodetic(scene.views[0].eye);
        const sim::geo::NedFrame ned = sim::geo::ned_frame(at.latitude, at.longitude);
        now_.field_sun = clouds::field_sun(now_.sun, -ned.down);
        const clouds::FieldEye eye = clouds::field_eye(
            scene.views[0].eye, -ned.down, at.height.si(), Atmosphere::kBottomRadiusKm * 1e3,
            static_cast<double>(VIPER_AROUND_M), scene.cloud_drift);
        now_.eye = {eye.place[0], eye.place[1]};
    }
}

std::array<float, 4> CloudsPass::layer() const {
    return {sky_.base, field_->high(), field_->low(), 0.0F};
}

void CloudsPass::add_shade_pass(PrepareContext& ctx) {
    gpu::CloudLightPush push{};
    const std::array<float, 4> l = layer();
    push.layer = {l[0], l[1], l[2], l[3]};
    write_veils(push.veils);
    ctx.graph.add_pass("clouds light",
                       {{&sun_depth_, Use::SampledCompute},
                        {&atmosphere_.air_places(), Use::SampledCompute},
                        {&shade_, Use::StorageWrite}},
                       [this, push, frame_set = ctx.frame_set](PassContext& c) {
                           const VkDescriptorSet sets[] = {frame_set, light_set_};
                           vkCmdBindPipeline(c.cmd, VK_PIPELINE_BIND_POINT_COMPUTE, shade_pipe_);
                           vkCmdBindDescriptorSets(c.cmd, VK_PIPELINE_BIND_POINT_COMPUTE,
                                                   light_layout_, 0, 2, sets, 0, nullptr);
                           vkCmdPushConstants(c.cmd, light_layout_, VK_SHADER_STAGE_ALL, 0,
                                              sizeof(push), &push);
                           const std::uint32_t groups = shade_.extent.width / 8;
                           const std::uint32_t maps = shade_.extent.depth;
                           vkCmdDispatch(c.cmd, groups, groups, maps);
                           c.dispatch_groups += std::uint64_t{groups} * groups * maps;
                       });
}

void CloudsPass::write_veils(std::span<gpu::vec4> veils) const {
    for (std::size_t i = 0; i < veils.size(); ++i) {
        const std::array<float, 4>& v = field_->veil_numbers[i];
        veils[i] = {v[0], v[1], v[2], v[3]};
    }
}

void CloudsPass::write_frame_set(VkDescriptorSet set) const {
    DescriptorWriter()
        .image(kCloudShade, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, shade_.view,
               VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL, field_sampler_)
        .write(ctx_.device(), set);
}

void CloudsPass::scene_uses(std::vector<ImageUse>& images, std::vector<BufferAccess>& /*buffers*/) {
    if (ok_ && settings_.clouds_on) {
        images.push_back({&shade_, Use::SampledGraphics});
        images.push_back({&atmosphere_.air_places(), Use::SampledGraphics});
    }
}

void CloudsPass::set_places(std::vector<clouds::Place> places) {
    if (!sky_.around || places.size() != places_.size()) {
        return;
    }
    field_->set_places(places);
    next_places_ = std::move(places);
}

void CloudsPass::prepare(PrepareContext& ctx) {
    ++frame_;
    if (!next_places_.empty()) {
        constexpr float kEach = 1.0F / 512.0F;  // of the way in each frame
        for (std::size_t i = 0; i < places_.size(); ++i) {
            places_[i] = clouds::between(places_[i], next_places_[i], kEach);
        }
    }
    if (!ok_ || !settings_.clouds_on) {
        return;
    }
    const CloudsField::Changed changed = field_->prepare(ctx, now_, sun_depth_);
    unsettled_ = changed.all ? kFarTurns + 1 : std::max(unsettled_ - 1, 0);
    if (changed.ground) {
        add_shade_pass(ctx);
    }
}

void CloudsPass::release(ViewImages& v) {
    ctx_.gpu().destroy_later(v.march);
    ctx_.gpu().destroy_later(v.behind);
    ctx_.free_later(v.behind_set);
    ctx_.free_later(v.far_new_set);
    ctx_.gpu().destroy_later(v.shared);
    ctx_.gpu().destroy_later(v.shared_distance);
    ctx_.gpu().destroy_later(v.far_new);
    ctx_.gpu().destroy_later(v.far_new_distance);
    v.far_frame = 0;
    for (std::size_t i = 0; i < 2; ++i) {
        ctx_.gpu().destroy_later(v.distance[i]);
        ctx_.gpu().destroy_later(v.smooth[i]);
        ctx_.gpu().destroy_later(v.far[i]);
        ctx_.gpu().destroy_later(v.far_distance[i]);
        ctx_.gpu().destroy_later(v.cells[i]);
    }
    for (std::size_t slot = 0; slot < v.sets.size(); ++slot) {
        ctx_.gpu().destroy_later(v.history[slot]);
        ctx_.gpu().destroy_later(v.far_block[slot]);
        for (auto* sets : {&v.march_sets[slot], &v.sets[slot], &v.far_sets[slot],
                           &v.final_sets[slot], &v.far_march_sets[slot], &v.cell_sets[slot]}) {
            for (VkDescriptorSet& set : *sets) {
                ctx_.free_later(set);
            }
        }
    }
    v.last_cameras.clear();
}

CloudsPass::ViewImages* CloudsPass::images_for(std::string_view name, ViewTarget& target,
                                               VkExtent2D march_extent, VkExtent2D shared_extent,
                                               std::uint32_t far_size) {
    // Where the eyes look is measured anew in each frame: a pixel more or less is no other size.
    const auto about = [](std::uint32_t a, std::uint32_t b) {
        return a > b ? a - b < 8 : b - a < 8;
    };
    const VkImageView depth_view = target.resolved_depth().view;
    ViewImages* found = nullptr;
    for (auto& v : views_) {
        if (v->name == name) {
            found = v.get();
        }
    }
    if (found == nullptr) {
        views_.push_back(std::make_unique<ViewImages>());
        found = views_.back().get();
        found->name = std::string{name};
    } else if (found->target_extent.width == target.extent.width &&
               found->target_extent.height == target.extent.height &&
               found->march_extent.width == march_extent.width &&
               found->march_extent.height == march_extent.height &&
               about(found->shared_extent.width, shared_extent.width) &&
               about(found->shared_extent.height, shared_extent.height) &&
               found->views == target.format.views && found->depth_view == depth_view &&
               found->far_size == far_size && found->sets[0][0] != VK_NULL_HANDLE) {
        last_march_extent_ = march_extent;
        return found;
    } else {
        release(*found);
    }
    Gpu& g = ctx_.gpu();
    found->target_extent = target.extent;
    found->march_extent = march_extent;
    found->shared_extent = shared_extent;
    found->views = target.format.views;
    found->depth_view = depth_view;
    found->far_size = far_size;
    ImageDesc desc;
    desc.extent = {march_extent.width, march_extent.height, 1};
    desc.layers = target.format.views;
    desc.view_type = VK_IMAGE_VIEW_TYPE_2D_ARRAY;
    desc.usage = VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_SAMPLED_BIT;
    desc.format = kMarchFormat;
    found->march = g.create_image(desc, std::format("clouds march ({})", name));
    ImageDesc small = desc;
    small.extent = {
        (target.extent.width + VIPER_CLOUDS_BEHIND_APART - 1) / VIPER_CLOUDS_BEHIND_APART,
        (target.extent.height + VIPER_CLOUDS_BEHIND_APART - 1) / VIPER_CLOUDS_BEHIND_APART, 1};
    found->behind = g.create_image(small, std::format("clouds behind ({})", name));
    found->behind_set = ctx_.allocate(set_layout_);
    bool made = found->march.image != VK_NULL_HANDLE && found->behind.image != VK_NULL_HANDLE &&
                found->behind_set != VK_NULL_HANDLE;
    const bool with_far = far_size > 0;
    // Without a far view far clouds are collected over the last frames, which takes these by turns.
    for (std::size_t i = 0; i < (with_far ? 1U : 2U); ++i) {
        desc.format = kDistanceFormat;
        found->distance[i] = g.create_image(desc, std::format("clouds distance {} ({})", i, name));
        made = made && found->distance[i].image != VK_NULL_HANDLE;
        if (!with_far) {
            desc.format = kMarchFormat;
            found->smooth[i] = g.create_image(desc, std::format("clouds smooth {} ({})", i, name));
            made = made && found->smooth[i].image != VK_NULL_HANDLE;
        }
    }
    if (with_far) {
        const auto image = [&](Image& to, VkFormat format, VkExtent2D size) {
            ImageDesc d = desc;
            d.layers = 1;
            d.format = format;
            d.extent = {size.width, size.height, 1};
            to = g.create_image(d, std::format("clouds for all eyes ({})", name));
            made = made && to.image != VK_NULL_HANDLE;
        };
        const VkExtent2D all{far_size, far_size};
        const VkExtent2D share{far_size / VIPER_CLOUDS_FAR_APART,
                               far_size / VIPER_CLOUDS_FAR_APART};
        desc.usage |= VK_IMAGE_USAGE_STORAGE_BIT;
        image(found->far_new, kMarchFormat, share);
        image(found->far_new_distance, kDistanceFormat, share);
        desc.usage &= ~static_cast<VkImageUsageFlags>(VK_IMAGE_USAGE_STORAGE_BIT);
        found->far_new_set = ctx_.allocate(far_set_layout_);
        made = made && found->far_new_set != VK_NULL_HANDLE;
        for (std::size_t i = 0; i < 2; ++i) {
            image(found->far[i], kMarchFormat, all);
            image(found->far_distance[i], kDistanceFormat, all);
        }
        if (shared_extent.width > 0) {
            image(found->shared, kMarchFormat, shared_extent);
            image(found->shared_distance, kDistanceFormat, shared_extent);
        }
        ImageDesc cells = desc;
        cells.format = VK_FORMAT_R8_UINT;
        cells.extent = {VIPER_CLOUDS_CELLS, VIPER_CLOUDS_CELLS, 1};
        cells.layers = VIPER_CELLS_FAR + 1;
        cells.usage = VK_IMAGE_USAGE_STORAGE_BIT | VK_IMAGE_USAGE_SAMPLED_BIT;
        for (Image& i : found->cells) {
            i = g.create_image(cells, std::format("clouds cells ({})", name));
            made = made && i.image != VK_NULL_HANDLE;
        }
    }
    for (std::size_t slot = 0; slot < found->sets.size(); ++slot) {
        found->far_block[slot] = g.create_buffer(
            sizeof(gpu::CloudsFar), VK_BUFFER_USAGE_UNIFORM_BUFFER_BIT, true, "clouds far view");
        made = made && found->far_block[slot].mapped != nullptr;
        found->history[slot] = g.create_buffer(
            sizeof(gpu::CloudsHistory), VK_BUFFER_USAGE_UNIFORM_BUFFER_BIT, true, "clouds history");
        made = made && found->history[slot].mapped != nullptr;
        for (std::size_t turn = 0; turn < 2; ++turn) {
            found->march_sets[slot][turn] = ctx_.allocate(march_set_layout_);
            found->far_march_sets[slot][turn] = ctx_.allocate(march_set_layout_);
            found->sets[slot][turn] = ctx_.allocate(set_layout_);
            found->far_sets[slot][turn] = ctx_.allocate(set_layout_);
            found->final_sets[slot][turn] = ctx_.allocate(set_layout_);
            found->cell_sets[slot][turn] = ctx_.allocate(cell_set_layout_);
            made = made && found->march_sets[slot][turn] != VK_NULL_HANDLE &&
                   found->far_march_sets[slot][turn] != VK_NULL_HANDLE &&
                   found->sets[slot][turn] != VK_NULL_HANDLE &&
                   found->far_sets[slot][turn] != VK_NULL_HANDLE &&
                   found->final_sets[slot][turn] != VK_NULL_HANDLE &&
                   found->cell_sets[slot][turn] != VK_NULL_HANDLE;
        }
    }
    if (!made) {
        VIPER_LOG_ERROR("render", "clouds: cannot create the march images of view {}", name);
        release(*found);
        found->views = 0;
        return nullptr;
    }
    last_march_extent_ = march_extent;
    VIPER_LOG_INFO("render", "clouds: march image {}x{} for view {} ({} eyes)", march_extent.width,
                   march_extent.height, name, target.format.views);
    constexpr VkImageLayout kRead = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
    constexpr VkDescriptorType kTexture = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
    const CloudsField& w = *field_;
    DescriptorWriter()
        .image(6, kTexture, depth_view, kRead, nearest_)
        .image(7, kTexture, scene_of(target).view, kRead, nearest_)
        .write(ctx_.device(), found->behind_set);
    if (with_far) {
        constexpr VkDescriptorType kWritten = VK_DESCRIPTOR_TYPE_STORAGE_IMAGE;
        DescriptorWriter()
            .image(0, kWritten, found->far_new.view, VK_IMAGE_LAYOUT_GENERAL)
            .image(1, kWritten, found->far_new_distance.view, VK_IMAGE_LAYOUT_GENERAL)
            .write(ctx_.device(), found->far_new_set);
    }
    for (std::size_t slot = 0; slot < found->sets.size(); ++slot) {
        for (std::size_t turn = 0; turn < 2; ++turn) {
            const VkImageView distance = found->distance[with_far ? 0 : turn].view;
            // For a march that goes on from another one.
            const auto march_set = [&](VkDescriptorSet to, VkImageView before,
                                       VkImageView before_distance) {
                DescriptorWriter()
                    .image(0, kTexture, w.field.view, kRead, field_sampler_)
                    // The clouds around the aircraft have no soft ones, and their shaders do not
                    // look.
                    .image(1, kTexture, (w.soft.view != VK_NULL_HANDLE ? w.soft : w.field).view,
                           kRead, field_sampler_)
                    .image(2, kTexture, w.noise.view, kRead, detail_sampler_)
                    .image(4, kTexture, w.open.view, kRead, field_sampler_)
                    .image(5, kTexture, w.sun.view, kRead, field_sampler_)
                    .image(6, kTexture, depth_view, kRead, nearest_)
                    .image(7, kTexture, before, kRead, nearest_)
                    .image(8, kTexture, before_distance, kRead, nearest_)
                    .image(10, kTexture, w.clear.view, kRead, nearest_)
                    .buffer(11, VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER, found->far_block[slot])
                    .image(12, kTexture, w.veils.view, kRead, veil_sampler_)
                    .write(ctx_.device(), to);
            };
            const bool with_shared = found->shared.view != VK_NULL_HANDLE;
            march_set(found->march_sets[slot][turn], found->march.view, distance);
            if (with_shared) {
                march_set(found->far_march_sets[slot][turn], found->shared.view,
                          found->shared_distance.view);
            }
            if (!with_far) {
                DescriptorWriter()
                    .image(6, kTexture, depth_view, kRead, nearest_)
                    .image(7, kTexture, found->march.view, kRead, ctx_.linear_clamp())
                    .image(8, kTexture, distance, kRead, nearest_)
                    .image(9, kTexture, found->smooth[turn].view, kRead, nearest_)
                    .image(10, kTexture, found->behind.view, kRead, ctx_.linear_clamp())
                    .buffer(11, VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER, found->history[slot])
                    .image(12, kTexture, found->smooth[1 - turn].view, kRead, ctx_.linear_clamp())
                    .image(13, kTexture, found->distance[1 - turn].view, kRead, nearest_)
                    .write(ctx_.device(), found->sets[slot][turn]);
                continue;
            }
            DescriptorWriter()
                .image(6, kTexture, depth_view, kRead, nearest_)
                .image(7, kTexture, found->far_new.view, kRead, nearest_)
                .image(8, kTexture, found->far_new_distance.view, kRead, nearest_)
                .image(9, kTexture, found->far_new.view, kRead, nearest_)
                .buffer(11, VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER, found->far_block[slot])
                .image(12, kTexture, found->far[1 - turn].view, kRead, ctx_.linear_clamp())
                .image(13, kTexture, found->far_distance[1 - turn].view, kRead, nearest_)
                .write(ctx_.device(), found->far_sets[slot][turn]);
            DescriptorWriter last;
            last.image(6, kTexture, depth_view, kRead, nearest_)
                .image(7, kTexture, found->far[turn].view, kRead, ctx_.linear_clamp())
                .image(8, kTexture, distance, kRead, nearest_)
                .image(9, kTexture, found->march.view, kRead, nearest_)
                .image(10, kTexture, found->behind.view, kRead, ctx_.linear_clamp())
                .buffer(11, VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER, found->far_block[slot])
                .image(12, kTexture, w.veils.view, kRead, veil_sampler_)
                .image(13, kTexture, found->far_distance[turn].view, kRead, nearest_)
                .image(16, kTexture, found->cells[turn].view, kRead, nearest_);
            if (with_shared) {
                last.image(14, kTexture, found->shared.view, kRead, nearest_)
                    .image(15, kTexture, found->shared_distance.view, kRead, nearest_);
            }
            last.write(ctx_.device(), found->final_sets[slot][turn]);
            DescriptorWriter()
                .image(0, kTexture, found->march.view, kRead, nearest_)
                .image(1, kTexture, (with_shared ? found->shared : found->march).view, kRead,
                       nearest_)
                .image(2, kTexture, found->far_new.view, kRead, nearest_)
                .image(3, kTexture, found->cells[1 - turn].view, kRead, nearest_)
                .image(4, VK_DESCRIPTOR_TYPE_STORAGE_IMAGE, found->cells[turn].view,
                       VK_IMAGE_LAYOUT_GENERAL)
                .buffer(11, VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER, found->far_block[slot])
                .write(ctx_.device(), found->cell_sets[slot][turn]);
        }
    }
    return found;
}

void CloudsPass::write_history(ViewImages& v, std::span<const SceneView> cameras,
                               std::uint32_t slot) {
    gpu::CloudsHistory h{};
    // A view that was not drawn for a while, or a jump: nothing to go by.
    constexpr std::uint64_t kFramesApart = 4;
    constexpr double kFarthest = 500.0;  // m
    bool known = v.last_cameras.size() == cameras.size() && frame_ - v.last_frame <= kFramesApart;
    for (std::size_t i = 0; known && i < cameras.size(); ++i) {
        const SceneView& last = v.last_cameras[i];
        const sim::Vec3 moved = cameras[i].eye - last.eye;
        known = sim::dot(moved, moved) < kFarthest * kFarthest;
        h.to_last[i] = to_float4x4(last.ecef_to_cam, to_float(last.ecef_to_cam * moved));
        h.fov[i] = {static_cast<float>(last.fov.left), static_cast<float>(last.fov.right),
                    static_cast<float>(last.fov.up), static_cast<float>(last.fov.down)};
    }
    h.keep.x = known ? static_cast<float>(std::clamp(settings_.clouds_keep, 0.0, 0.98)) : 0.0F;
    std::memcpy(v.history[slot].mapped, &h, sizeof h);
    v.last_cameras.assign(cameras.begin(), cameras.end());
    v.last_frame = frame_;
}

void CloudsPass::write_far(ViewImages& v, std::span<const SceneView> cameras,
                           const clouds::SharedView& shared, std::uint32_t slot) {
    // Room around what the eyes see, for the head to turn in before the view has to follow. Turning
    // it means looking up all of the image between its pixels once, which blurs it a little.
    constexpr double kRoom = 0.21;  // rad
    constexpr double kFollow = 0.17;
    constexpr double kWidest = 1.40;
    sim::Vec3 ahead{};
    for (const SceneView& c : cameras) {
        ahead = ahead + c.ecef_to_cam.r[2];
    }
    ahead = sim::normalized(ahead);
    double corner = 0.0;  // the farthest any eye sees from there
    for (const SceneView& c : cameras) {
        for (const double x : {-c.fov.left, c.fov.right}) {
            for (const double y : {-c.fov.up, c.fov.down}) {
                const sim::Vec3 d = c.ecef_to_cam.transposed() * sim::Vec3{x, y, 1.0};
                const double cosine = sim::dot(sim::normalized(d), ahead);
                corner = std::max(corner, std::acos(std::clamp(cosine, -1.0, 1.0)));
            }
        }
    }
    const sim::Vec3 eye = cameras[0].eye;
    const sim::Vec3 moved = eye - v.far_eye;
    constexpr double kFarthest = 500.0;  // m
    const bool known = v.far_frame != 0 && frame_ - v.far_frame <= 4 &&
                       sim::dot(moved, moved) < kFarthest * kFarthest;
    const Mat3d last_axes = v.far_axes;
    const double last_half_angle = v.far_half_angle;
    if (!known || sim::dot(v.far_axes.r[2], ahead) < std::cos(kFollow)) {
        const sim::Vec3 right = sim::normalized(sim::cross(cameras[0].ecef_to_cam.r[1], ahead));
        v.far_axes.r = {right, sim::cross(ahead, right), ahead};
    }
    v.far_half_angle = std::min(corner + kRoom, kWidest);
    v.far_eye = eye;
    v.far_frame = frame_;

    gpu::CloudsFar b{};
    b.axes = to_float4x4(v.far_axes.transposed());
    b.to_last = to_float4x4(last_axes, to_float(last_axes * moved));
    b.shape = {static_cast<float>(v.far_half_angle), static_cast<float>(v.far_size),
               known ? 1.0F : 0.0F, static_cast<float>(last_half_angle)};
    // Each step goes to another row and another column: no lines run through the picture.
    constexpr int kApart = VIPER_CLOUDS_FAR_APART;
    const int turn = static_cast<int>(v.far_turns++ % kFarTurns);
    const int row = turn % kApart;
    const int column = (turn / kApart + 2 * row) % kApart;
    // As much until a pixel's next turn as is kept elsewhere in as many frames.
    const double keep =
        unsettled_ > 0 ? 0.0 : std::pow(std::clamp(settings_.clouds_keep, 0.0, 0.98), kFarTurns);
    b.turn = {static_cast<float>(column), static_cast<float>(row), static_cast<float>(keep),
              1.0e-3F * sky_.soft};
    write_veils(b.veils);
    const std::array<float, 4>& air = field_->air();
    b.air = {air[0], air[1], air[2], air[3]};
    // Two closed decks, seen from between them, meet at the horizon: sky would show there if they
    // faded before.
    const float reach = 1.0e3F * sky_.reach;
    const auto eye_height = static_cast<float>(sim::geo::to_geodetic(eye).height.si());
    const auto& veils = field_->veil_numbers;
    const bool over_a_veil = std::any_of(veils.begin(), veils.end(), [&](const auto& veil) {
        return veil[2] > 0.0F && eye_height > veil[0] - 0.5F * veil[1];
    });
    b.reach = {reach, (reach < 1.0e3F * clouds::kFarthestReach ? 0.35F : 0.92F) * reach,
               clouds::lid_over(sky_), over_a_veil ? 1.0F : 0.0F};
    b.shared_axes = to_float4x4(shared.axes.transposed());
    b.shared_edges = {static_cast<float>(-std::atan(shared.fov.left)),
                      static_cast<float>(-std::atan(shared.fov.up)),
                      static_cast<float>(std::atan(shared.fov.right)),
                      static_cast<float>(std::atan(shared.fov.down))};
    std::memcpy(v.far_block[slot].mapped, &b, sizeof b);
}

void CloudsPass::add_overlay_passes(OverlayContext& rc) {
    ViewTarget& t = rc.target;
    if (!ok_ || !settings_.clouds_on || !t.valid()) {
        return;
    }
    const Pipes* pipes = pipes_.find(t.format);
    if (pipes == nullptr || pipes->march == VK_NULL_HANDLE) {
        return;
    }
    const clouds::QualityNumbers quality =
        settings_.clouds_tuned.value_or(clouds::quality_numbers(settings_.clouds_quality));
    const double scale =
        clouds::effective_scale(settings_.clouds_march_scale, settings_.clouds_quality);
    const clouds::Extent2 target{t.extent.width, t.extent.height};
    clouds::Extent2 size = clouds::march_extent(target, scale);
    std::vector<Fov> fovs;
    std::vector<Mat3d> to_eyes;
    fovs.reserve(rc.cameras.size());
    to_eyes.reserve(rc.cameras.size());
    for (const SceneView& eye : rc.cameras) {
        fovs.push_back(eye.fov);
        to_eyes.push_back(eye.ecef_to_cam);
    }
    const bool headset = t.format.views > 1;
    const clouds::SharedView all = clouds::shared_view(to_eyes, fovs);
    if (headset) {
        size = clouds::march_extent_by_angle(target, fovs, scale);
    }
    // As many pixels as this over the eye's, and it is as fine as the middle of the eye's image: it
    // is even in angle and holds what is seen across the corners and the room.
    constexpr double kFarWide = 1.15;
    const bool with_far = settings_.clouds_far_view && quality.near_steps > 0 && rc.name == "main";
    const auto far_pixels = static_cast<std::uint32_t>(
        kFarWide * static_cast<double>(quality.far_scale) * target.width);
    const std::uint32_t far_size =
        with_far ? far_pixels / VIPER_CLOUDS_FAR_APART * VIPER_CLOUDS_FAR_APART : 0;
    // As many clouds as both eyes can share are marched once for both of them.
    const clouds::Extent2 shared_size =
        headset && with_far ? clouds::shared_extent(size, fovs, all.fov) : clouds::Extent2{0, 0};
    if (headset && with_far) {
        size = clouds::march_extent(size, static_cast<double>(quality.close_scale));
    }
    ViewImages* v = images_for(rc.name, t, {size.width, size.height},
                               {shared_size.width, shared_size.height}, far_size);
    if (v == nullptr) {
        return;
    }

    if (rc.name == "main") {
        const double sharp_to = headset ? settings_.sharp_to : 1.0;
        march_rate_.update({size.width, size.height}, fovs, sharp_to, true);
        shared_rate_.update(v->shared_extent, {&all.fov, 1}, sharp_to, true);
    }
    const bool looked_into =
        settings_.debug_view == DebugView::Rays || settings_.debug_view == DebugView::Waiting;
    if (rc.name == "main") {
        if (!looked_into || !field_->boxes()) {
            rays_.reset();
        } else if (!rays_) {
            rays_ =
                std::make_unique<CloudsRays>(ctx_, march_set_layout_, far_set_layout_, set_layout_);
        }
    }
    const CloudsRays::Pipes* const counting =
        rays_ && with_far ? rays_->pipes(t.format, kMarchFormat, kDistanceFormat) : nullptr;
    v->turn = 1 - v->turn;
    if (!with_far) {
        write_history(*v, rc.cameras, rc.slot);
    }
    write_far(*v, rc.cameras, all, rc.slot);
    Image* const image = &v->march;
    Image* const distance = &v->distance[with_far ? 0 : v->turn];

    const std::array<float, 4> l = layer();
    gpu::CloudsPush push{};
    push.layer = {l[0], l[1], l[2], headset ? 1.0F : 0.0F};
    push.near_plane = static_cast<float>(settings_.near_plane);
    push.march_width = static_cast<float>(size.width);
    push.samples =
        static_cast<int>(clouds::effective_steps(settings_.clouds_steps, settings_.clouds_quality));
    push.sharpen = quality.sharpen;
    push.blurs = field_->shapes() ? 3.0F : field_->glows() ? 1.0F : 0.0F;

    push.bright = settings_.clouds_look.bright;
    push.shade = settings_.clouds_look.shade;
    push.relief = settings_.clouds_look.relief;

    gpu::CloudsPush near_push = push;
    if (settings_.clouds_steps == 0) {
        near_push.samples = static_cast<int>(quality.near_steps);
    }
    const VkDescriptorSet set = v->sets[rc.slot][v->turn];
    const std::string suffix = rc.name == "main" ? "" : std::format(" ({})", rc.name);
    // One fullscreen triangle into `images`, for every eye in `view_mask`, or as many tiles as
    // these vertices make.
    const auto draw = [frame_set = rc.frame_set](
                          PassContext& c, VkPipelineLayout layout, VkDescriptorSet with,
                          VkPipeline pipe, VkExtent2D extent, std::span<Image* const> images,
                          VkAttachmentLoadOp load, std::uint32_t view_mask,
                          const gpu::CloudsPush& numbers, const void* rate,
                          const Image* tested = nullptr, VkPipeline for_sky = VK_NULL_HANDLE,
                          std::uint32_t vertices = 3, VkDescriptorSet third = VK_NULL_HANDLE) {
        std::array<VkRenderingAttachmentInfo, 2> colors{};
        for (std::size_t i = 0; i < images.size(); ++i) {
            colors[i].sType = VK_STRUCTURE_TYPE_RENDERING_ATTACHMENT_INFO;
            colors[i].imageView = images[i]->view;
            colors[i].imageLayout = VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL;
            colors[i].loadOp = load;
            colors[i].storeOp = VK_ATTACHMENT_STORE_OP_STORE;
        }
        VkRenderingInfo ri{};
        ri.sType = VK_STRUCTURE_TYPE_RENDERING_INFO;
        ri.pNext = rate;
        ri.renderArea = {{0, 0}, extent};
        ri.layerCount = 1;
        ri.viewMask = view_mask;
        ri.colorAttachmentCount = static_cast<std::uint32_t>(images.size());
        ri.pColorAttachments = colors.data();
        VkRenderingAttachmentInfo test{};
        if (tested != nullptr) {
            test.sType = VK_STRUCTURE_TYPE_RENDERING_ATTACHMENT_INFO;
            test.imageView = tested->view;
            test.imageLayout = VK_IMAGE_LAYOUT_DEPTH_READ_ONLY_OPTIMAL;
            test.loadOp = VK_ATTACHMENT_LOAD_OP_LOAD;
            test.storeOp = VK_ATTACHMENT_STORE_OP_NONE;
            ri.pDepthAttachment = &test;
        }
        vkCmdBeginRendering(c.cmd, &ri);
        set_viewport(c.cmd, extent);
        const VkDescriptorSet sets[] = {frame_set, with, third};
        vkCmdBindDescriptorSets(c.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, layout, 0,
                                third == VK_NULL_HANDLE ? 2 : 3, sets, 0, nullptr);
        vkCmdPushConstants(c.cmd, layout, VK_SHADER_STAGE_ALL, 0, sizeof(numbers), &numbers);
        for (const VkPipeline p : {pipe, for_sky}) {
            if (p != VK_NULL_HANDLE) {
                vkCmdBindPipeline(c.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, p);
                vkCmdDraw(c.cmd, vertices, 1, 0, 0);
                ++c.draws;
            }
        }
        vkCmdEndRendering(c.cmd);
    };

    Image* depth = &t.resolved_depth();
    // What every step of the march reads; `before`: the images of the one before it.
    const auto read_by_march = [&](Use use, std::span<Image* const> before) {
        CloudsField& w = *field_;
        std::vector<ImageUse> uses;
        for (Image* i : {depth, &w.field, &w.clear, &w.noise, &w.sun, &w.open, &w.soft}) {
            if (i->view != VK_NULL_HANDLE) {
                uses.push_back({i, use});
            }
        }
        for (Image* i : before) {
            uses.push_back({i, use});
        }
        return uses;
    };
    // One step of the march: `pipe` writes `to` and `far`, and reads `before` as `with` says.
    const auto march = [&](std::string_view step, VkPipeline pipe, VkDescriptorSet with,
                           const std::vector<Image*>& before, Image* to, Image* far,
                           const gpu::CloudsPush& numbers, std::uint32_t mask, const void* rate) {
        std::vector<ImageUse> uses = read_by_march(Use::SampledGraphics, before);
        uses.push_back({to, Use::ColorWrite});
        uses.push_back({far, Use::ColorWrite});
        std::vector<BufferAccess> buffers;
        atmosphere_.table_uses(uses, buffers);  // haze, transmittance and sky irradiance
        if (counting != nullptr) {
            const std::vector<BufferAccess> written =
                rays_->written(BufferUse::StorageReadWriteFragment);
            buffers.insert(buffers.end(), written.begin(), written.end());
        }
        rc.graph.add_pass(
            std::format("clouds {}{}", step, suffix), std::move(uses), std::move(buffers),
            [to, far, draw, pipe, with, numbers, mask, rate,
             layout = counting != nullptr ? rays_->march_layout() : march_layout_,
             third = counting != nullptr ? rays_->set() : VK_NULL_HANDLE,
             extent = VkExtent2D{to->extent.width, to->extent.height}](PassContext& c) {
                Image* const images[] = {to, far};
                // Every pixel is written.
                draw(c, layout, with, pipe, extent, images, VK_ATTACHMENT_LOAD_OP_DONT_CARE, mask,
                     numbers, rate, nullptr, VK_NULL_HANDLE, 3, third);
            });
    };
    const auto march_far = [&](VkDescriptorSet with, std::span<Image* const> before) {
        std::vector<ImageUse> uses = read_by_march(Use::SampledCompute, before);
        std::vector<ImageUse> tables;
        std::vector<BufferAccess> buffers;
        atmosphere_.table_uses(tables, buffers);
        for (const ImageUse& u : tables) {
            uses.push_back({u.image, Use::SampledCompute});
        }
        uses.push_back({&v->far_new, Use::StorageWrite});
        uses.push_back({&v->far_new_distance, Use::StorageWrite});
        if (counting != nullptr) {
            const std::vector<BufferAccess> written =
                rays_->written(BufferUse::StorageReadWriteCompute);
            buffers.insert(buffers.end(), written.begin(), written.end());
        }
        gpu::CloudsPush numbers = push;
        numbers.samples = static_cast<int>(settings_.clouds_steps != 0 ? 4 * settings_.clouds_steps
                                                                       : quality.far_steps);
        rc.graph.add_pass(
            "clouds far" + suffix, std::move(uses), std::move(buffers),
            [with, numbers, written = v->far_new_set, frame_set = rc.frame_set,
             extent = v->far_new.extent, pipe = counting != nullptr ? counting->far : pipes->far,
             layout = counting != nullptr ? rays_->far_layout() : far_layout_,
             last = counting != nullptr ? rays_->set() : VK_NULL_HANDLE](PassContext& c) {
                const VkDescriptorSet sets[] = {frame_set, with, written, last};
                vkCmdBindPipeline(c.cmd, VK_PIPELINE_BIND_POINT_COMPUTE, pipe);
                vkCmdBindDescriptorSets(c.cmd, VK_PIPELINE_BIND_POINT_COMPUTE, layout, 0,
                                        last == VK_NULL_HANDLE ? 3 : 4, sets, 0, nullptr);
                vkCmdPushConstants(c.cmd, layout, VK_SHADER_STAGE_ALL, 0, sizeof(numbers),
                                   &numbers);
                const std::uint32_t x = (extent.width + 7) / 8;  // clouds_far.comp
                const std::uint32_t y = (extent.height + 3) / 4;
                vkCmdDispatch(c.cmd, x, y, 1);
                c.dispatch_groups += std::uint64_t{x} * y;
            });
    };
    // Lays the clouds over the scene. With MSAA over each of its samples: a pixel that the rim of a
    // ridge or of the cockpit covers in part shows cloud in the rest of it, not the clear sky.
    Image* const color = &scene_of(t);
    Image* const tested = t.multisampled() ? &t.depth : nullptr;
    const auto last_step = [&](VkPipeline pipe, VkPipeline for_sky, VkDescriptorSet with,
                               const std::vector<Image*>& read, std::uint32_t vertices = 3) {
        rc.graph.add_pass("clouds behind" + suffix,
                          {{depth, Use::SampledGraphics},
                           {color, Use::SampledGraphics},
                           {&v->behind, Use::ColorWrite}},
                          [v, draw, push, eyes = t.format.view_mask(), layout = layout_,
                           pipe = pipes->behind](PassContext& c) {
                              Image* const images[] = {&v->behind};
                              draw(c, layout, v->behind_set, pipe,
                                   {v->behind.extent.width, v->behind.extent.height}, images,
                                   VK_ATTACHMENT_LOAD_OP_DONT_CARE, eyes, push, nullptr);
                          });
        std::vector<ImageUse> uses{{depth, Use::SampledGraphics},
                                   {&v->behind, Use::SampledGraphics},
                                   {color, Use::ColorWrite}};
        if (tested != nullptr) {
            uses.push_back({tested, Use::DepthTest});
        }
        for (Image* r : read) {
            uses.push_back({r, Use::SampledGraphics});
        }
        rc.graph.add_pass(
            "clouds upsample" + suffix, std::move(uses),
            [color, tested, draw, with, eyes = t.format.view_mask(), push, pipe, for_sky, vertices,
             rate = rc.edge_rate, layout = layout_, extent = t.extent](PassContext& c) {
                Image* const images[] = {color};
                draw(c, layout, with, pipe, extent, images, VK_ATTACHMENT_LOAD_OP_LOAD, eyes, push,
                     rate, tested, for_sky, vertices);
            });
    };
    const std::uint32_t eyes = t.format.view_mask();
    const VkDescriptorSet march_set = v->march_sets[rc.slot][v->turn];
    if (!with_far) {
        Image* const smooth = &v->smooth[v->turn];
        march("march", pipes->march, march_set, {}, image, distance, push, eyes, nullptr);
        rc.graph.add_pass("clouds smooth" + suffix,
                          {{image, Use::SampledGraphics},
                           {distance, Use::SampledGraphics},
                           {&v->smooth[1 - v->turn], Use::SampledGraphics},
                           {&v->distance[1 - v->turn], Use::SampledGraphics},
                           {smooth, Use::ColorWrite}},
                          [v, smooth, draw, set, eyes, push, layout = layout_,
                           pipe = pipes->smooth](PassContext& c) {
                              Image* const images[] = {smooth};
                              draw(c, layout, set, pipe, v->march_extent, images,
                                   VK_ATTACHMENT_LOAD_OP_DONT_CARE, eyes, push, nullptr);
                          });
        last_step(pipes->upsample, pipes->sky_upsample, set, {smooth, distance});
        return;
    }
    Image* const far = &v->far[v->turn];
    Image* const far_distance = &v->far_distance[v->turn];
    if (counting != nullptr) {
        rays_->add_clear_pass(rc.graph, rc.slot);
    }
    march("march", counting != nullptr ? counting->near : pipes->near, march_set, {}, image,
          distance, near_push, eyes, march_rate_.next());
    std::vector<Image*> seen{image, distance};
    if (headset) {
        near_push.march_width = static_cast<float>(v->shared_extent.width);
        march("shared", counting != nullptr ? counting->shared : pipes->shared, march_set,
              {image, distance}, &v->shared, &v->shared_distance, near_push, 1,
              shared_rate_.next());
        Image* const before[] = {&v->shared, &v->shared_distance};
        march_far(v->far_march_sets[rc.slot][v->turn], before);
        seen.insert(seen.end(), {&v->shared, &v->shared_distance});
    } else {
        march_far(march_set, seen);
    }
    seen.insert(seen.end(), {far, far_distance});
    rc.graph.add_pass("clouds far keep" + suffix,
                      {{&v->far_new, Use::SampledGraphics},
                       {&v->far_new_distance, Use::SampledGraphics},
                       {&v->far[1 - v->turn], Use::SampledGraphics},
                       {&v->far_distance[1 - v->turn], Use::SampledGraphics},
                       {far, Use::ColorWrite},
                       {far_distance, Use::ColorWrite}},
                      [far, far_distance, draw, push, layout = layout_, pipe = pipes->far_keep,
                       with = v->far_sets[rc.slot][v->turn], size = v->far_size](PassContext& c) {
                          Image* const images[] = {far, far_distance};
                          draw(c, layout, with, pipe, {size, size}, images,
                               VK_ATTACHMENT_LOAD_OP_DONT_CARE, 0, push, nullptr);
                      });
    std::vector<ImageUse> looked_at{{image, Use::SampledCompute},
                                    {&v->far_new, Use::SampledCompute},
                                    {&v->cells[1 - v->turn], Use::SampledCompute},
                                    {&v->cells[v->turn], Use::StorageWrite}};
    if (headset) {
        looked_at.push_back({&v->shared, Use::SampledCompute});
    }
    rc.graph.add_pass(
        "clouds tiles" + suffix, std::move(looked_at),
        [this, frame_set = rc.frame_set, set = v->cell_sets[rc.slot][v->turn]](PassContext& c) {
            const VkDescriptorSet sets[] = {frame_set, set};
            vkCmdBindPipeline(c.cmd, VK_PIPELINE_BIND_POINT_COMPUTE, cell_pipe_);
            vkCmdBindDescriptorSets(c.cmd, VK_PIPELINE_BIND_POINT_COMPUTE, cell_layout_, 0, 2, sets,
                                    0, nullptr);
            constexpr std::uint32_t kGroups = VIPER_CLOUDS_CELLS / 8;
            vkCmdDispatch(c.cmd, kGroups, kGroups, VIPER_CELLS_FAR + 1);
            c.dispatch_groups += std::uint64_t{kGroups} * kGroups * (VIPER_CELLS_FAR + 1);
        });
    seen.push_back(&v->cells[v->turn]);
    const auto tiles = [](std::uint32_t pixels) {
        return (pixels + VIPER_CLOUDS_TILE - 1) / VIPER_CLOUDS_TILE;
    };
    last_step(pipes->upsample_far, pipes->sky_upsample_far, v->final_sets[rc.slot][v->turn], seen,
              6 * tiles(t.extent.width) * tiles(t.extent.height));
    if (counting == nullptr) {
        return;
    }
    rays_->add_count_pass(rc.graph, rc.slot);
    rc.graph.add_pass(
        "clouds rays",
        {{image, Use::SampledGraphics},
         {headset ? &v->shared : image, Use::SampledGraphics},
         {far, Use::SampledGraphics},
         {color, Use::ColorWrite}},
        {rays_->shown()},
        [color, draw, eyes, push, with = v->final_sets[rc.slot][v->turn],
         layout = rays_->picture_layout(), third = rays_->set(), extent = t.extent,
         pipe = settings_.debug_view == DebugView::Rays ? counting->picture
                                                        : counting->waiting](PassContext& c) {
            Image* const images[] = {color};
            draw(c, layout, with, pipe, extent, images, VK_ATTACHMENT_LOAD_OP_LOAD, eyes, push,
                 nullptr, nullptr, VK_NULL_HANDLE, 3, third);
        });
}

}  // namespace viper::render
