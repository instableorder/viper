#include "clouds_pass.hpp"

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

// One draw into `images`: a fullscreen triangle for every eye in `view_mask`, or as many tiles as
// these vertices make.
struct Draw {
    VkPipelineLayout layout = VK_NULL_HANDLE;
    std::array<VkDescriptorSet, 3> sets{};  // the third may be missing
    VkPipeline pipe = VK_NULL_HANDLE;
    VkPipeline for_sky = VK_NULL_HANDLE;  // after it, if there is one
    VkExtent2D extent{};
    VkAttachmentLoadOp load = VK_ATTACHMENT_LOAD_OP_DONT_CARE;  // every pixel is written
    std::uint32_t view_mask = 0;
    const void* rate = nullptr;     // EdgeRate::next
    const Image* tested = nullptr;  // a depth that is tested, not written
    std::uint32_t vertices = 3;
};

void draw(PassContext& c, const Draw& d, std::span<Image* const> images,
          const gpu::CloudsPush& push) {
    std::array<VkRenderingAttachmentInfo, 2> colors{};
    for (std::size_t i = 0; i < images.size(); ++i) {
        colors[i].sType = VK_STRUCTURE_TYPE_RENDERING_ATTACHMENT_INFO;
        colors[i].imageView = images[i]->view;
        colors[i].imageLayout = VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL;
        colors[i].loadOp = d.load;
        colors[i].storeOp = VK_ATTACHMENT_STORE_OP_STORE;
    }
    VkRenderingInfo ri{};
    ri.sType = VK_STRUCTURE_TYPE_RENDERING_INFO;
    ri.pNext = d.rate;
    ri.renderArea = {{0, 0}, d.extent};
    ri.layerCount = 1;
    ri.viewMask = d.view_mask;
    ri.colorAttachmentCount = static_cast<std::uint32_t>(images.size());
    ri.pColorAttachments = colors.data();
    VkRenderingAttachmentInfo test{};
    if (d.tested != nullptr) {
        test.sType = VK_STRUCTURE_TYPE_RENDERING_ATTACHMENT_INFO;
        test.imageView = d.tested->view;
        test.imageLayout = VK_IMAGE_LAYOUT_DEPTH_READ_ONLY_OPTIMAL;
        test.loadOp = VK_ATTACHMENT_LOAD_OP_LOAD;
        test.storeOp = VK_ATTACHMENT_STORE_OP_NONE;
        ri.pDepthAttachment = &test;
    }
    vkCmdBeginRendering(c.cmd, &ri);
    set_viewport(c.cmd, d.extent);
    vkCmdBindDescriptorSets(c.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, d.layout, 0,
                            d.sets[2] == VK_NULL_HANDLE ? 2 : 3, d.sets.data(), 0, nullptr);
    vkCmdPushConstants(c.cmd, d.layout, VK_SHADER_STAGE_ALL, 0, sizeof push, &push);
    for (const VkPipeline p : {d.pipe, d.for_sky}) {
        if (p != VK_NULL_HANDLE) {
            vkCmdBindPipeline(c.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, p);
            vkCmdDraw(c.cmd, d.vertices, 1, 0, 0);
            ++c.draws;
        }
    }
    vkCmdEndRendering(c.cmd);
}

// Of a step for a view: those of the main one have no name in it.
std::string pass_name(std::string_view step, const OverlayContext& rc) {
    return rc.name == "main" ? std::format("clouds {}", step)
                             : std::format("clouds {} ({})", step, rc.name);
}

void append(std::vector<BufferAccess>& to, const std::vector<BufferAccess>& more) {
    to.insert(to.end(), more.begin(), more.end());
}

}  // namespace

// Set 1 of the march: 0 field, 2 the smallest eddies, 4 openness, 5 depth to the sun,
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
    if (places_.empty()) {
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
    std::vector<BindingDesc> march = textures({0, 2, 4, 5, 6, 7, 8, 10, 12}, kMarching);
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
    field_ = std::make_unique<CloudsAround>(ctx_, sky_, places_, field_sampler_);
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
    const auto map = [&g](VkFormat format, std::string_view name) {
        return g.create_image(volume(format, VIPER_BOX_GROUND_SIZE, VIPER_BOXES, kWritten), name);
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
    const auto with = [&](std::string_view fragment) {
        d.fragment = fragment;
        return create_graphics_pipeline(ctx_.gpu(), d);
    };
    p.march = with("clouds_march.frag");
    const bool headset = format.views > 1;
    p.near = with(headset ? "clouds_near.frag+SHARED" : "clouds_near.frag");
    if (headset) {
        d.view_mask = 1;  // one picture, shaded as coarsely at its edge as those of the eyes
        p.shared = with("clouds_shared.frag");
    }
    d.view_mask = 0;
    p.far = create_compute_pipeline(
        ctx_.gpu(), headset ? "clouds_far.comp+SHARED" : "clouds_far.comp", far_layout_);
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
    if (places.size() != places_.size()) {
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
    const CloudsAround::Changed changed = field_->prepare(ctx, now_, sun_depth_);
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
    found->target_extent = target.extent;
    found->march_extent = march_extent;
    found->shared_extent = shared_extent;
    found->views = target.format.views;
    found->depth_view = depth_view;
    found->far_size = far_size;
    if (!create_images(*found)) {
        VIPER_LOG_ERROR("render", "clouds: cannot create the march images of view {}", name);
        release(*found);
        found->views = 0;
        return nullptr;
    }
    write_sets(*found, scene_of(target).view);
    last_march_extent_ = march_extent;
    VIPER_LOG_INFO("render", "clouds: march image {}x{} for view {} ({} eyes)", march_extent.width,
                   march_extent.height, name, target.format.views);
    return found;
}

bool CloudsPass::create_images(ViewImages& v) {
    Gpu& g = ctx_.gpu();
    ImageDesc desc;
    desc.extent = {v.march_extent.width, v.march_extent.height, 1};
    desc.layers = v.views;
    desc.view_type = VK_IMAGE_VIEW_TYPE_2D_ARRAY;
    desc.usage = VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_SAMPLED_BIT;
    desc.format = kMarchFormat;
    v.march = g.create_image(desc, std::format("clouds march ({})", v.name));
    ImageDesc small = desc;
    small.extent = {
        (v.target_extent.width + VIPER_CLOUDS_BEHIND_APART - 1) / VIPER_CLOUDS_BEHIND_APART,
        (v.target_extent.height + VIPER_CLOUDS_BEHIND_APART - 1) / VIPER_CLOUDS_BEHIND_APART, 1};
    v.behind = g.create_image(small, std::format("clouds behind ({})", v.name));
    v.behind_set = ctx_.allocate(set_layout_);
    bool made = v.march.image != VK_NULL_HANDLE && v.behind.image != VK_NULL_HANDLE &&
                v.behind_set != VK_NULL_HANDLE;
    const bool with_far = v.far_size > 0;
    // Without a far view far clouds are collected over the last frames, which takes these by turns.
    for (std::size_t i = 0; i < (with_far ? 1U : 2U); ++i) {
        desc.format = kDistanceFormat;
        v.distance[i] = g.create_image(desc, std::format("clouds distance {} ({})", i, v.name));
        made = made && v.distance[i].image != VK_NULL_HANDLE;
        if (!with_far) {
            desc.format = kMarchFormat;
            v.smooth[i] = g.create_image(desc, std::format("clouds smooth {} ({})", i, v.name));
            made = made && v.smooth[i].image != VK_NULL_HANDLE;
        }
    }
    if (with_far) {
        const auto image = [&](Image& to, VkFormat format, VkExtent2D size) {
            ImageDesc d = desc;
            d.layers = 1;
            d.format = format;
            d.extent = {size.width, size.height, 1};
            to = g.create_image(d, std::format("clouds for all eyes ({})", v.name));
            made = made && to.image != VK_NULL_HANDLE;
        };
        const VkExtent2D all{v.far_size, v.far_size};
        const VkExtent2D share{v.far_size / VIPER_CLOUDS_FAR_APART,
                               v.far_size / VIPER_CLOUDS_FAR_APART};
        desc.usage |= VK_IMAGE_USAGE_STORAGE_BIT;
        image(v.far_new, kMarchFormat, share);
        image(v.far_new_distance, kDistanceFormat, share);
        desc.usage &= ~static_cast<VkImageUsageFlags>(VK_IMAGE_USAGE_STORAGE_BIT);
        v.far_new_set = ctx_.allocate(far_set_layout_);
        made = made && v.far_new_set != VK_NULL_HANDLE;
        for (std::size_t i = 0; i < 2; ++i) {
            image(v.far[i], kMarchFormat, all);
            image(v.far_distance[i], kDistanceFormat, all);
        }
        if (v.shared_extent.width > 0) {
            image(v.shared, kMarchFormat, v.shared_extent);
            image(v.shared_distance, kDistanceFormat, v.shared_extent);
        }
        ImageDesc cells = desc;
        cells.format = VK_FORMAT_R8_UINT;
        cells.extent = {VIPER_CLOUDS_CELLS, VIPER_CLOUDS_CELLS, 1};
        cells.layers = VIPER_CELLS_FAR + 1;
        cells.usage = VK_IMAGE_USAGE_STORAGE_BIT | VK_IMAGE_USAGE_SAMPLED_BIT;
        for (Image& i : v.cells) {
            i = g.create_image(cells, std::format("clouds cells ({})", v.name));
            made = made && i.image != VK_NULL_HANDLE;
        }
    }
    for (std::size_t slot = 0; slot < v.sets.size(); ++slot) {
        v.far_block[slot] = g.create_buffer(
            sizeof(gpu::CloudsFar), VK_BUFFER_USAGE_UNIFORM_BUFFER_BIT, true, "clouds far view");
        made = made && v.far_block[slot].mapped != nullptr;
        v.history[slot] = g.create_buffer(
            sizeof(gpu::CloudsHistory), VK_BUFFER_USAGE_UNIFORM_BUFFER_BIT, true, "clouds history");
        made = made && v.history[slot].mapped != nullptr;
        for (std::size_t turn = 0; turn < 2; ++turn) {
            v.march_sets[slot][turn] = ctx_.allocate(march_set_layout_);
            v.far_march_sets[slot][turn] = ctx_.allocate(march_set_layout_);
            v.sets[slot][turn] = ctx_.allocate(set_layout_);
            v.far_sets[slot][turn] = ctx_.allocate(set_layout_);
            v.final_sets[slot][turn] = ctx_.allocate(set_layout_);
            v.cell_sets[slot][turn] = ctx_.allocate(cell_set_layout_);
            made = made && v.march_sets[slot][turn] != VK_NULL_HANDLE &&
                   v.far_march_sets[slot][turn] != VK_NULL_HANDLE &&
                   v.sets[slot][turn] != VK_NULL_HANDLE &&
                   v.far_sets[slot][turn] != VK_NULL_HANDLE &&
                   v.final_sets[slot][turn] != VK_NULL_HANDLE &&
                   v.cell_sets[slot][turn] != VK_NULL_HANDLE;
        }
    }
    return made;
}

void CloudsPass::write_sets(const ViewImages& v, VkImageView scene) {
    constexpr VkImageLayout kRead = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
    constexpr VkDescriptorType kTexture = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
    const CloudsAround& w = *field_;
    DescriptorWriter()
        .image(6, kTexture, v.depth_view, kRead, nearest_)
        .image(7, kTexture, scene, kRead, nearest_)
        .write(ctx_.device(), v.behind_set);
    const bool with_far = v.far_size > 0;
    if (with_far) {
        constexpr VkDescriptorType kWritten = VK_DESCRIPTOR_TYPE_STORAGE_IMAGE;
        DescriptorWriter()
            .image(0, kWritten, v.far_new.view, VK_IMAGE_LAYOUT_GENERAL)
            .image(1, kWritten, v.far_new_distance.view, VK_IMAGE_LAYOUT_GENERAL)
            .write(ctx_.device(), v.far_new_set);
    }
    for (std::size_t slot = 0; slot < v.sets.size(); ++slot) {
        for (std::size_t turn = 0; turn < 2; ++turn) {
            const VkImageView distance = v.distance[with_far ? 0 : turn].view;
            // For a march that goes on from another one.
            const auto march_set = [&](VkDescriptorSet to, VkImageView before,
                                       VkImageView before_distance) {
                DescriptorWriter()
                    .image(0, kTexture, w.field.view, kRead, field_sampler_)
                    .image(2, kTexture, w.noise.view, kRead, detail_sampler_)
                    .image(4, kTexture, w.open.view, kRead, field_sampler_)
                    .image(5, kTexture, w.sun.view, kRead, field_sampler_)
                    .image(6, kTexture, v.depth_view, kRead, nearest_)
                    .image(7, kTexture, before, kRead, nearest_)
                    .image(8, kTexture, before_distance, kRead, nearest_)
                    .image(10, kTexture, w.clear.view, kRead, nearest_)
                    .buffer(11, VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER, v.far_block[slot])
                    .image(12, kTexture, w.veils.view, kRead, veil_sampler_)
                    .write(ctx_.device(), to);
            };
            const bool with_shared = v.shared.view != VK_NULL_HANDLE;
            march_set(v.march_sets[slot][turn], v.march.view, distance);
            if (with_shared) {
                march_set(v.far_march_sets[slot][turn], v.shared.view, v.shared_distance.view);
            }
            if (!with_far) {
                DescriptorWriter()
                    .image(6, kTexture, v.depth_view, kRead, nearest_)
                    .image(7, kTexture, v.march.view, kRead, ctx_.linear_clamp())
                    .image(8, kTexture, distance, kRead, nearest_)
                    .image(9, kTexture, v.smooth[turn].view, kRead, nearest_)
                    .image(10, kTexture, v.behind.view, kRead, ctx_.linear_clamp())
                    .buffer(11, VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER, v.history[slot])
                    .image(12, kTexture, v.smooth[1 - turn].view, kRead, ctx_.linear_clamp())
                    .image(13, kTexture, v.distance[1 - turn].view, kRead, nearest_)
                    .write(ctx_.device(), v.sets[slot][turn]);
                continue;
            }
            DescriptorWriter()
                .image(6, kTexture, v.depth_view, kRead, nearest_)
                .image(7, kTexture, v.far_new.view, kRead, nearest_)
                .image(8, kTexture, v.far_new_distance.view, kRead, nearest_)
                .image(9, kTexture, v.far_new.view, kRead, nearest_)
                .buffer(11, VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER, v.far_block[slot])
                .image(12, kTexture, v.far[1 - turn].view, kRead, ctx_.linear_clamp())
                .image(13, kTexture, v.far_distance[1 - turn].view, kRead, nearest_)
                .write(ctx_.device(), v.far_sets[slot][turn]);
            DescriptorWriter last;
            last.image(6, kTexture, v.depth_view, kRead, nearest_)
                .image(7, kTexture, v.far[turn].view, kRead, ctx_.linear_clamp())
                .image(8, kTexture, distance, kRead, nearest_)
                .image(9, kTexture, v.march.view, kRead, nearest_)
                .image(10, kTexture, v.behind.view, kRead, ctx_.linear_clamp())
                .buffer(11, VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER, v.far_block[slot])
                .image(12, kTexture, w.veils.view, kRead, veil_sampler_)
                .image(13, kTexture, v.far_distance[turn].view, kRead, nearest_)
                .image(16, kTexture, v.cells[turn].view, kRead, nearest_);
            if (with_shared) {
                last.image(14, kTexture, v.shared.view, kRead, nearest_)
                    .image(15, kTexture, v.shared_distance.view, kRead, nearest_);
            }
            last.write(ctx_.device(), v.final_sets[slot][turn]);
            DescriptorWriter()
                .image(0, kTexture, v.march.view, kRead, nearest_)
                .image(1, kTexture, (with_shared ? v.shared : v.march).view, kRead, nearest_)
                .image(2, kTexture, v.far_new.view, kRead, nearest_)
                .image(3, kTexture, v.cells[1 - turn].view, kRead, nearest_)
                .image(4, VK_DESCRIPTOR_TYPE_STORAGE_IMAGE, v.cells[turn].view,
                       VK_IMAGE_LAYOUT_GENERAL)
                .buffer(11, VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER, v.far_block[slot])
                .write(ctx_.device(), v.cell_sets[slot][turn]);
        }
    }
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
    b.turn = {static_cast<float>(column), static_cast<float>(row), static_cast<float>(keep), 0.0F};
    write_veils(b.veils);
    // Two closed decks, seen from between them, meet at the horizon: sky would show there if they
    // faded before.
    const float reach = 1.0e3F * sky_.reach;
    const auto eye_height = static_cast<float>(sim::geo::to_geodetic(eye).height.si());
    const auto& veils = field_->veil_numbers;
    const bool over_a_veil = std::any_of(veils.begin(), veils.end(), [&](const auto& veil) {
        return veil[2] > 0.0F && eye_height > veil[0] - 0.5F * veil[1];
    });
    b.reach = {reach, (reach < 1.0e3F * clouds::kFarthestReach ? 0.35F : 0.92F) * reach,
               over_a_veil ? 1.0F : 0.0F, 0.0F};
    b.shared_axes = to_float4x4(shared.axes.transposed());
    b.shared_edges = {static_cast<float>(-std::atan(shared.fov.left)),
                      static_cast<float>(-std::atan(shared.fov.up)),
                      static_cast<float>(std::atan(shared.fov.right)),
                      static_cast<float>(std::atan(shared.fov.down))};
    std::memcpy(v.far_block[slot].mapped, &b, sizeof b);
}

CloudsPass::Sizes CloudsPass::sizes_for(const OverlayContext& rc,
                                        const clouds::QualityNumbers& quality) const {
    Sizes to;
    std::vector<Mat3d> to_eyes;
    to.fovs.reserve(rc.cameras.size());
    to_eyes.reserve(rc.cameras.size());
    for (const SceneView& eye : rc.cameras) {
        to.fovs.push_back(eye.fov);
        to_eyes.push_back(eye.ecef_to_cam);
    }
    to.shared_view = clouds::shared_view(to_eyes, to.fovs);
    const bool headset = rc.target.format.views > 1;
    const double scale =
        clouds::effective_scale(settings_.clouds_march_scale, settings_.clouds_quality);
    const clouds::Extent2 target{rc.target.extent.width, rc.target.extent.height};
    clouds::Extent2 size = headset ? clouds::march_extent_by_angle(target, to.fovs, scale)
                                   : clouds::march_extent(target, scale);
    if (settings_.clouds_far_view && quality.near_steps > 0 && rc.name == "main") {
        // As many pixels as this over the eye's, and it is as fine as the middle of the eye's
        // image: it is even in angle and holds what is seen across the corners and the room.
        constexpr double kFarWide = 1.15;
        const auto pixels = static_cast<std::uint32_t>(
            kFarWide * static_cast<double>(quality.far_scale) * target.width);
        to.far_size = pixels / VIPER_CLOUDS_FAR_APART * VIPER_CLOUDS_FAR_APART;
        if (headset) {
            // As many clouds as both eyes can share are marched once for both of them.
            const clouds::Extent2 shared = clouds::shared_extent(size, to.fovs, to.shared_view.fov);
            to.shared = {shared.width, shared.height};
            size = clouds::march_extent(size, static_cast<double>(quality.close_scale));
        }
    }
    to.march = {size.width, size.height};
    return to;
}

gpu::CloudsPush CloudsPass::push_for(const OverlayContext& rc,
                                     const clouds::QualityNumbers& quality,
                                     std::uint32_t march_width) const {
    const std::array<float, 4> l = layer();
    gpu::CloudsPush push{};
    push.layer = {l[0], l[1], l[2], rc.target.format.views > 1 ? 1.0F : 0.0F};
    push.near_plane = static_cast<float>(settings_.near_plane);
    push.march_width = static_cast<float>(march_width);
    push.samples =
        static_cast<int>(clouds::effective_steps(settings_.clouds_steps, settings_.clouds_quality));
    push.sharpen = quality.sharpen;
    push.bright = settings_.clouds_look.bright;
    push.shade = settings_.clouds_look.shade;
    push.relief = settings_.clouds_look.relief;
    return push;
}

std::vector<ImageUse> CloudsPass::read_by_march(ViewTarget& t, Use use,
                                                std::span<Image* const> before) {
    CloudsAround& w = *field_;
    std::vector<ImageUse> uses;
    for (Image* i : {&t.resolved_depth(), &w.field, &w.clear, &w.noise, &w.sun, &w.open}) {
        uses.push_back({i, use});
    }
    for (Image* i : before) {
        uses.push_back({i, use});
    }
    return uses;
}

void CloudsPass::add_march(OverlayContext& rc, std::string_view step, const March& m) {
    std::vector<ImageUse> uses = read_by_march(rc.target, Use::SampledGraphics, m.before);
    uses.push_back({m.to, Use::ColorWrite});
    uses.push_back({m.distance, Use::ColorWrite});
    std::vector<BufferAccess> buffers;
    atmosphere_.table_uses(uses, buffers);  // haze, transmittance and sky irradiance
    Draw d{.layout = march_layout_,
           .sets = {rc.frame_set, m.set},
           .pipe = m.pipe,
           .extent = {m.to->extent.width, m.to->extent.height},
           .view_mask = m.view_mask,
           .rate = m.rate};
    if (m.counted) {
        append(buffers, rays_->written(BufferUse::StorageReadWriteFragment));
        d.layout = rays_->march_layout();
        d.sets[2] = rays_->set();
    }
    rc.graph.add_pass(pass_name(step, rc), std::move(uses), std::move(buffers),
                      [d, to = m.to, distance = m.distance, push = m.push](PassContext& c) {
                          Image* const images[] = {to, distance};
                          draw(c, d, images, push);
                      });
}

void CloudsPass::add_far_march(OverlayContext& rc, ViewImages& v, const March& m) {
    std::vector<ImageUse> uses = read_by_march(rc.target, Use::SampledCompute, m.before);
    std::vector<ImageUse> tables;
    std::vector<BufferAccess> buffers;
    atmosphere_.table_uses(tables, buffers);
    for (const ImageUse& u : tables) {
        uses.push_back({u.image, Use::SampledCompute});
    }
    uses.push_back({&v.far_new, Use::StorageWrite});
    uses.push_back({&v.far_new_distance, Use::StorageWrite});
    if (m.counted) {
        append(buffers, rays_->written(BufferUse::StorageReadWriteCompute));
    }
    rc.graph.add_pass(
        pass_name("far", rc), std::move(uses), std::move(buffers),
        [m, written = v.far_new_set, frame_set = rc.frame_set, extent = v.far_new.extent,
         layout = m.counted ? rays_->far_layout() : far_layout_,
         last = m.counted ? rays_->set() : VK_NULL_HANDLE](PassContext& c) {
            const VkDescriptorSet sets[] = {frame_set, m.set, written, last};
            vkCmdBindPipeline(c.cmd, VK_PIPELINE_BIND_POINT_COMPUTE, m.pipe);
            vkCmdBindDescriptorSets(c.cmd, VK_PIPELINE_BIND_POINT_COMPUTE, layout, 0,
                                    last == VK_NULL_HANDLE ? 3 : 4, sets, 0, nullptr);
            vkCmdPushConstants(c.cmd, layout, VK_SHADER_STAGE_ALL, 0, sizeof m.push, &m.push);
            const std::uint32_t x = (extent.width + 7) / 8;  // clouds_far.comp
            const std::uint32_t y = (extent.height + 3) / 4;
            vkCmdDispatch(c.cmd, x, y, 1);
            c.dispatch_groups += std::uint64_t{x} * y;
        });
}

void CloudsPass::add_far_keep(OverlayContext& rc, ViewImages& v, VkPipeline pipe,
                              const gpu::CloudsPush& push) {
    Image* const far = &v.far[v.turn];
    Image* const distance = &v.far_distance[v.turn];
    const Draw d{.layout = layout_,
                 .sets = {rc.frame_set, v.far_sets[rc.slot][v.turn]},
                 .pipe = pipe,
                 .extent = {v.far_size, v.far_size}};
    rc.graph.add_pass(pass_name("far keep", rc),
                      {{&v.far_new, Use::SampledGraphics},
                       {&v.far_new_distance, Use::SampledGraphics},
                       {&v.far[1 - v.turn], Use::SampledGraphics},
                       {&v.far_distance[1 - v.turn], Use::SampledGraphics},
                       {far, Use::ColorWrite},
                       {distance, Use::ColorWrite}},
                      [d, far, distance, push](PassContext& c) {
                          Image* const images[] = {far, distance};
                          draw(c, d, images, push);
                      });
}

void CloudsPass::add_smooth(OverlayContext& rc, ViewImages& v, VkPipeline pipe,
                            const gpu::CloudsPush& push) {
    Image* const smooth = &v.smooth[v.turn];
    const Draw d{.layout = layout_,
                 .sets = {rc.frame_set, v.sets[rc.slot][v.turn]},
                 .pipe = pipe,
                 .extent = v.march_extent,
                 .view_mask = rc.target.format.view_mask()};
    rc.graph.add_pass(pass_name("smooth", rc),
                      {{&v.march, Use::SampledGraphics},
                       {&v.distance[v.turn], Use::SampledGraphics},
                       {&v.smooth[1 - v.turn], Use::SampledGraphics},
                       {&v.distance[1 - v.turn], Use::SampledGraphics},
                       {smooth, Use::ColorWrite}},
                      [d, smooth, push](PassContext& c) {
                          Image* const images[] = {smooth};
                          draw(c, d, images, push);
                      });
}

void CloudsPass::add_tiles(OverlayContext& rc, ViewImages& v) {
    std::vector<ImageUse> uses{{&v.march, Use::SampledCompute},
                               {&v.far_new, Use::SampledCompute},
                               {&v.cells[1 - v.turn], Use::SampledCompute},
                               {&v.cells[v.turn], Use::StorageWrite}};
    if (v.shared.view != VK_NULL_HANDLE) {
        uses.push_back({&v.shared, Use::SampledCompute});
    }
    rc.graph.add_pass(
        pass_name("tiles", rc), std::move(uses),
        [this, frame_set = rc.frame_set, set = v.cell_sets[rc.slot][v.turn]](PassContext& c) {
            const VkDescriptorSet sets[] = {frame_set, set};
            vkCmdBindPipeline(c.cmd, VK_PIPELINE_BIND_POINT_COMPUTE, cell_pipe_);
            vkCmdBindDescriptorSets(c.cmd, VK_PIPELINE_BIND_POINT_COMPUTE, cell_layout_, 0, 2, sets,
                                    0, nullptr);
            constexpr std::uint32_t kGroups = VIPER_CLOUDS_CELLS / 8;
            vkCmdDispatch(c.cmd, kGroups, kGroups, VIPER_CELLS_FAR + 1);
            c.dispatch_groups += std::uint64_t{kGroups} * kGroups * (VIPER_CELLS_FAR + 1);
        });
}

void CloudsPass::add_last_step(OverlayContext& rc, ViewImages& v, const Last& last,
                               const gpu::CloudsPush& push) {
    ViewTarget& t = rc.target;
    Image* const depth = &t.resolved_depth();
    Image* const color = &scene_of(t);
    const Draw blur{.layout = layout_,
                    .sets = {rc.frame_set, v.behind_set},
                    .pipe = last.behind,
                    .extent = {v.behind.extent.width, v.behind.extent.height},
                    .view_mask = t.format.view_mask()};
    rc.graph.add_pass(pass_name("behind", rc),
                      {{depth, Use::SampledGraphics},
                       {color, Use::SampledGraphics},
                       {&v.behind, Use::ColorWrite}},
                      [blur, behind = &v.behind, push](PassContext& c) {
                          Image* const images[] = {behind};
                          draw(c, blur, images, push);
                      });
    std::vector<ImageUse> uses{
        {depth, Use::SampledGraphics}, {&v.behind, Use::SampledGraphics}, {color, Use::ColorWrite}};
    Image* const tested = t.multisampled() ? &t.depth : nullptr;
    if (tested != nullptr) {
        uses.push_back({tested, Use::DepthTest});
    }
    for (Image* r : last.read) {
        uses.push_back({r, Use::SampledGraphics});
    }
    const Draw d{.layout = layout_,
                 .sets = {rc.frame_set, last.set},
                 .pipe = last.pipe,
                 .for_sky = last.for_sky,
                 .extent = t.extent,
                 .load = VK_ATTACHMENT_LOAD_OP_LOAD,
                 .view_mask = t.format.view_mask(),
                 .rate = rc.edge_rate,
                 .tested = tested,
                 .vertices = last.vertices};
    rc.graph.add_pass(pass_name("upsample", rc), std::move(uses), [d, color, push](PassContext& c) {
        Image* const images[] = {color};
        draw(c, d, images, push);
    });
}

void CloudsPass::add_rays_picture(OverlayContext& rc, ViewImages& v, VkPipeline pipe,
                                  const gpu::CloudsPush& push) {
    Image* const color = &scene_of(rc.target);
    const Draw d{.layout = rays_->picture_layout(),
                 .sets = {rc.frame_set, v.final_sets[rc.slot][v.turn], rays_->set()},
                 .pipe = pipe,
                 .extent = rc.target.extent,
                 .load = VK_ATTACHMENT_LOAD_OP_LOAD,
                 .view_mask = rc.target.format.view_mask()};
    rays_->add_count_pass(rc.graph, rc.slot);
    rc.graph.add_pass(
        "clouds rays",
        {{&v.march, Use::SampledGraphics},
         {v.shared.view != VK_NULL_HANDLE ? &v.shared : &v.march, Use::SampledGraphics},
         {&v.far[v.turn], Use::SampledGraphics},
         {color, Use::ColorWrite}},
        {rays_->shown()}, [d, color, push](PassContext& c) {
            Image* const images[] = {color};
            draw(c, d, images, push);
        });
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
    const Sizes sizes = sizes_for(rc, quality);
    ViewImages* const v = images_for(rc.name, t, sizes.march, sizes.shared, sizes.far_size);
    if (v == nullptr) {
        return;
    }
    const bool headset = t.format.views > 1;
    const bool with_far = sizes.far_size > 0;
    if (rc.name == "main") {
        const double sharp_to = headset ? settings_.sharp_to : 1.0;
        march_rate_.update(sizes.march, sizes.fovs, sharp_to, true);
        shared_rate_.update(v->shared_extent, {&sizes.shared_view.fov, 1}, sharp_to, true);
        const bool looked_into =
            settings_.debug_view == DebugView::Rays || settings_.debug_view == DebugView::Waiting;
        if (!looked_into) {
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
    write_far(*v, rc.cameras, sizes.shared_view, rc.slot);

    const gpu::CloudsPush push = push_for(rc, quality, sizes.march.width);
    March near{.pipe = pipes->march,
               .set = v->march_sets[rc.slot][v->turn],
               .before = {},
               .to = &v->march,
               .distance = &v->distance[with_far ? 0 : v->turn],
               .view_mask = t.format.view_mask(),
               .push = push};
    if (!with_far) {
        add_march(rc, "march", near);
        add_smooth(rc, *v, pipes->smooth, push);
        add_last_step(rc, *v,
                      {.behind = pipes->behind,
                       .pipe = pipes->upsample,
                       .for_sky = pipes->sky_upsample,
                       .set = v->sets[rc.slot][v->turn],
                       .read = {&v->smooth[v->turn], near.distance}},
                      push);
        return;
    }
    if (counting != nullptr) {
        rays_->add_clear_pass(rc.graph, rc.slot);
    }
    near.counted = counting != nullptr;
    near.pipe = counting != nullptr ? counting->near : pipes->near;
    near.rate = march_rate_.next();
    if (settings_.clouds_steps == 0) {
        near.push.samples = static_cast<int>(quality.near_steps);
    }
    add_march(rc, "march", near);
    std::vector<Image*> seen{near.to, near.distance};
    March last = near;  // before the far one
    if (headset) {
        last.pipe = counting != nullptr ? counting->shared : pipes->shared;
        last.before = {near.to, near.distance};
        last.to = &v->shared;
        last.distance = &v->shared_distance;
        last.view_mask = 1;
        last.rate = shared_rate_.next();
        last.push.march_width = static_cast<float>(v->shared_extent.width);
        add_march(rc, "shared", last);
        seen.insert(seen.end(), {last.to, last.distance});
    }
    March far{.pipe = counting != nullptr ? counting->far : pipes->far,
              .set = headset ? v->far_march_sets[rc.slot][v->turn] : near.set,
              .before = {last.to, last.distance},
              .counted = counting != nullptr,
              .push = push};
    far.push.samples = static_cast<int>(settings_.clouds_steps != 0 ? 4 * settings_.clouds_steps
                                                                    : quality.far_steps);
    add_far_march(rc, *v, far);
    add_far_keep(rc, *v, pipes->far_keep, push);
    add_tiles(rc, *v);
    seen.insert(seen.end(), {&v->far[v->turn], &v->far_distance[v->turn], &v->cells[v->turn]});
    const auto tiles = [](std::uint32_t pixels) {
        return (pixels + VIPER_CLOUDS_TILE - 1) / VIPER_CLOUDS_TILE;
    };
    add_last_step(rc, *v,
                  {.behind = pipes->behind,
                   .pipe = pipes->upsample_far,
                   .for_sky = pipes->sky_upsample_far,
                   .set = v->final_sets[rc.slot][v->turn],
                   .read = std::move(seen),
                   .vertices = 6 * tiles(t.extent.width) * tiles(t.extent.height)},
                  push);
    if (counting != nullptr) {
        add_rays_picture(
            rc, *v, settings_.debug_view == DebugView::Rays ? counting->picture : counting->waiting,
            push);
    }
}

}  // namespace viper::render
