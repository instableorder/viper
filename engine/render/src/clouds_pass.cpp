#include "clouds_pass.hpp"

#include "shader_types.hpp"

#include <viper/core/log.hpp>
#include <viper/render/clouds.hpp>
#include <viper/sim/geo.hpp>

#include <algorithm>
#include <array>
#include <clouds_light.h>
#include <cstring>
#include <format>
#include <span>
#include <utility>

namespace viper::render {

namespace {

constexpr VkFormat kMarchFormat = VK_FORMAT_R16G16B16A16_SFLOAT;
constexpr VkFormat kDistanceFormat = VK_FORMAT_R32G32_SFLOAT;
constexpr VkColorComponentFlags kRgb =
    VK_COLOR_COMPONENT_R_BIT | VK_COLOR_COMPONENT_G_BIT | VK_COLOR_COMPONENT_B_BIT;

static_assert(sizeof(gpu::CloudsPush) <= kPushBytes && sizeof(gpu::CloudLightPush) <= kPushBytes);

constexpr std::uint32_t kSunLayers = VIPER_CLOUDS_SUN_LAYERS;
// In so many frames each pixel of the far view is marched once.
constexpr int kFarTurns = VIPER_CLOUDS_FAR_APART * VIPER_CLOUDS_FAR_APART;
constexpr std::uint32_t kOpenLayers = VIPER_CLOUDS_OPEN_LAYERS;
// The sun crosses this in a fiftieth of a second. Less is a clock that stands still.
constexpr double kSunStill = 1e-12;
// One minus the cosine of half a degree. A sun that jumps further lights everything at once.
constexpr double kSunJump = 3.8e-5;
// A tenth of a degree, some 24 s: the light on heaps of cloud changes faster than that on sheets.
constexpr double kGlowSunJump = 1.5e-6;

double apart(const sim::Vec3& a, const sim::Vec3& b) {
    const sim::Vec3 d = a - b;
    return 0.5 * sim::dot(d, d);  // one minus the cosine, without its rounding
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

// Fills an image that shaders read, all mips packed one after the other, before the first frame.
bool upload(Gpu& g, Image& image, const ImageDesc& desc, std::uint32_t texel_bytes,
            std::span<const std::uint8_t> bytes, std::string_view name) {
    image = g.create_image(desc, name);
    Buffer staging =
        g.create_buffer(bytes.size(), VK_BUFFER_USAGE_TRANSFER_SRC_BIT, true, "clouds staging");
    if (image.image == VK_NULL_HANDLE || staging.mapped == nullptr) {
        g.destroy(staging);
        VIPER_LOG_ERROR("render", "clouds: cannot create the image {}", name);
        return false;
    }
    std::memcpy(staging.mapped, bytes.data(), bytes.size());
    constexpr VkImageLayout kDst = VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL;
    constexpr VkImageLayout kRead = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
    constexpr VkPipelineStageFlags2 kStage =
        VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT | VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT;
    g.submit_now([&](VkCommandBuffer cmd) {
        image_barrier(cmd, image.image, VK_IMAGE_ASPECT_COLOR_BIT, VK_IMAGE_LAYOUT_UNDEFINED, kDst,
                      VK_PIPELINE_STAGE_2_NONE, VK_ACCESS_2_NONE, VK_PIPELINE_STAGE_2_COPY_BIT,
                      VK_ACCESS_2_TRANSFER_WRITE_BIT);
        VkDeviceSize offset = 0;
        for (std::uint32_t mip = 0; mip < desc.mips; ++mip) {
            VkBufferImageCopy r{};
            r.bufferOffset = offset;
            r.imageSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, mip, 0, 1};
            r.imageExtent = {std::max(desc.extent.width >> mip, 1U),
                             std::max(desc.extent.height >> mip, 1U),
                             std::max(desc.extent.depth >> mip, 1U)};
            vkCmdCopyBufferToImage(cmd, staging.buffer, image.image, kDst, 1, &r);
            offset += VkDeviceSize{r.imageExtent.width} * r.imageExtent.height *
                      r.imageExtent.depth * texel_bytes;
        }
        image_barrier(cmd, image.image, VK_IMAGE_ASPECT_COLOR_BIT, kDst, kRead,
                      VK_PIPELINE_STAGE_2_COPY_BIT, VK_ACCESS_2_TRANSFER_WRITE_BIT, kStage,
                      VK_ACCESS_2_SHADER_SAMPLED_READ_BIT);
    });
    g.destroy(staging);
    // submit_now waited: the graph finds the image readable as it is.
    image.layout = kRead;
    image.stage = kStage;
    image.access = VK_ACCESS_2_SHADER_SAMPLED_READ_BIT;
    return true;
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

bool upload_cloud_image(Gpu& g, Image& image, const ImageDesc& desc, std::uint32_t texel_bytes,
                        std::span<const std::uint8_t> bytes, std::string_view name) {
    return upload(g, image, desc, texel_bytes, bytes, name);
}

// Set 1. 0 shape, 1 map, 2 detail; 3 and 4 the light volumes as the shaders that fill them write
// them; read by the march (4, 5) they are plain textures. 6 depth, 7 the image and 8 the distances
// of the step before, 9 the far view, 10 the lanes, 11 where the far view looks, 13 its distances.
// For the smoothing and the upsample: 7 the march image (linear), 8 its distances, 9 the smoothed
// image, 11 where the last frame looked from, 12 its smoothed image, 13 its distances; the same for
// what is kept of the far view, with its images.
CloudsPass::CloudsPass(RenderContext& ctx, Atmosphere& atmosphere, const clouds::FieldStyle& style)
    : ctx_(ctx), atmosphere_(atmosphere), field_(style) {
    if (!ctx_.gpu().storage_image_extended()) {
        VIPER_LOG_ERROR("render",
                        "clouds: the GPU cannot write the light volumes "
                        "(shaderStorageImageExtendedFormats)");
        return;
    }
    constexpr VkDescriptorType kTexture = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
    const auto textures = [](std::initializer_list<std::uint32_t> at) {
        std::vector<BindingDesc> bindings;
        for (const std::uint32_t b : at) {
            bindings.push_back({b, kTexture, VK_SHADER_STAGE_FRAGMENT_BIT});
        }
        return bindings;
    };
    // Sets of their own for the march and for what comes after it: with 14 bindings in one, used or
    // not, the march took 8 % longer (RTX 5090, driver 620.85).
    std::vector<BindingDesc> march = textures({0, 1, 2, 4, 5, 6, 7, 8, 9, 10, 12, 13});
    march.push_back({11, VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER, VK_SHADER_STAGE_FRAGMENT_BIT});
    march_set_layout_ = create_set_layout(ctx_.gpu(), march);
    march_layout_ = ctx_.pipeline_layout(march_set_layout_);
    std::vector<BindingDesc> bindings = textures({6, 7, 8, 9, 12, 13});
    bindings.push_back({11, VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER, VK_SHADER_STAGE_FRAGMENT_BIT});
    set_layout_ = create_set_layout(ctx_.gpu(), bindings);
    layout_ = ctx_.pipeline_layout(set_layout_);
    constexpr VkShaderStageFlags kCompute = VK_SHADER_STAGE_COMPUTE_BIT;
    const BindingDesc light[] = {{0, kTexture, kCompute},
                                 {1, kTexture, kCompute},
                                 {2, kTexture, kCompute},
                                 {3, VK_DESCRIPTOR_TYPE_STORAGE_IMAGE, kCompute},
                                 {4, VK_DESCRIPTOR_TYPE_STORAGE_IMAGE, kCompute},
                                 {5, kTexture, kCompute},
                                 {6, VK_DESCRIPTOR_TYPE_STORAGE_IMAGE, kCompute},
                                 {7, kTexture, kCompute}};
    light_set_layout_ = create_set_layout(ctx_.gpu(), light);
    light_layout_ = ctx_.pipeline_layout(light_set_layout_);
    constexpr VkSamplerAddressMode kRepeat = VK_SAMPLER_ADDRESS_MODE_REPEAT;
    constexpr VkSamplerAddressMode kEdge = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
    const VkDevice d = ctx_.device();
    field_sampler_ = make_sampler(d, VK_FILTER_LINEAR, kRepeat, kEdge, "vkCreateSampler (clouds)");
    detail_sampler_ =
        make_sampler(d, VK_FILTER_LINEAR, kRepeat, kRepeat, "vkCreateSampler (cloud detail)");
    nearest_ = make_sampler(d, VK_FILTER_NEAREST, kEdge, kEdge, "vkCreateSampler (clouds march)");
    ok_ = march_set_layout_ != VK_NULL_HANDLE && march_layout_ != VK_NULL_HANDLE &&
          set_layout_ != VK_NULL_HANDLE && layout_ != VK_NULL_HANDLE &&
          light_set_layout_ != VK_NULL_HANDLE && light_layout_ != VK_NULL_HANDLE &&
          field_sampler_ != VK_NULL_HANDLE && detail_sampler_ != VK_NULL_HANDLE &&
          nearest_ != VK_NULL_HANDLE && create_field() && create_light();
    if (ok_ && style.name == "lab") {
        lab_ = std::make_unique<CloudsLab>(ctx_, field_sampler_, detail_sampler_, sun_depth_);
        ok_ = lab_->ok();
    }
    if (ok_ && style.name == clouds::kWeather.name) {
        weather_ = std::make_unique<CloudsWeather>(ctx_, style.weather, field_sampler_);
        veil_sampler_ =
            make_sampler(d, VK_FILTER_LINEAR, kRepeat, kEdge, "vkCreateSampler (cloud veils)",
                         ctx_.gpu().limits().maxSamplerAnisotropy);
        ok_ = weather_->ok() && veil_sampler_ != VK_NULL_HANDLE;
        if (ok_) {
            DescriptorWriter()
                .image(7, kTexture, weather_->veils.view, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL,
                       veil_sampler_)
                .write(d, light_set_);
        }
    }
}

CloudsPass::Volumes CloudsPass::volumes() noexcept {
    if (lab_) {
        return {&lab_->field, &lab_->cells, &lab_->lighting,
                &sun_depth_,  &lab_->clear, "+CLOUD_LAB"};
    }
    if (weather_) {
        return {&weather_->field,
                &weather_->noise,
                &weather_->open,
                &weather_->sun,
                &weather_->clear,
                weather_->shapes()  ? "+CLOUD_WEATHER+CLOUD_SHAPES"
                : weather_->glows() ? "+CLOUD_WEATHER+CLOUD_GLOWS"
                                    : "+CLOUD_WEATHER"};
    }
    return {&shape_, &detail_, &openness_, &sun_depth_, &lanes_, ""};
}

CloudsPass::~CloudsPass() {
    lab_.reset();
    weather_.reset();
    Gpu& g = ctx_.gpu();
    pipes_.destroy_all(g);
    for (auto& v : views_) {
        release(*v);
    }
    for (Image* i : {&shape_, &map_, &lanes_, &detail_, &sun_depth_, &openness_, &shade_}) {
        g.destroy_later(*i);
    }
    g.destroy_later(sun_pipe_);
    g.destroy_later(open_pipe_);
    g.destroy_later(shade_pipe_);
    const VkDevice d = ctx_.device();
    destroy_layout(d, march_layout_);
    destroy_layout(d, march_set_layout_);
    destroy_layout(d, layout_);
    destroy_layout(d, set_layout_);
    destroy_layout(d, light_layout_);
    destroy_layout(d, light_set_layout_);
    for (VkSampler* s : {&field_sampler_, &detail_sampler_, &nearest_, &veil_sampler_}) {
        if (*s != VK_NULL_HANDLE) {
            vkDestroySampler(d, *s, nullptr);
        }
    }
}

bool CloudsPass::create_field() {
    Gpu& g = ctx_.gpu();
    coverage_ = field_.style().coverage;
    ImageDesc map;
    map.format = VK_FORMAT_R8G8B8A8_UNORM;
    map.extent = {VIPER_CLOUDS_MAP_SIZE, VIPER_CLOUDS_MAP_SIZE, 1};
    map.usage = VK_IMAGE_USAGE_SAMPLED_BIT | VK_IMAGE_USAGE_TRANSFER_DST_BIT;
    constexpr VkImageUsageFlags kCopied = VK_IMAGE_USAGE_TRANSFER_DST_BIT;
    ImageDesc detail = volume(VK_FORMAT_R8G8B8A8_UNORM, VIPER_CLOUDS_DETAIL_SIZE,
                              VIPER_CLOUDS_DETAIL_SIZE, kCopied);
    detail.mips = VIPER_CLOUDS_DETAIL_LEVELS;
    const clouds::CloudField::Map there = field_.map(coverage_);
    return upload(
               g, shape_,
               volume(VK_FORMAT_R8_UNORM, VIPER_CLOUDS_SHAPE_SIZE, field_.shape_layers(), kCopied),
               1, field_.shape(), "cloud shape") &&
           upload(g, map_, map, 4, there.clouds, "cloud map") &&
           upload(g, lanes_,
                  volume(VK_FORMAT_R8_UNORM, VIPER_CLOUDS_LANE_SIZE,
                         VIPER_CLOUDS_LANE_LAYERS * VIPER_CLOUDS_LANE_EIGHTHS, kCopied),
                  1, there.lanes, "cloud lanes") &&
           upload(g, detail_, detail, 4, clouds::bake_detail(), "cloud detail");
}

bool CloudsPass::create_light() {
    Gpu& g = ctx_.gpu();
    constexpr VkImageUsageFlags kWritten = VK_IMAGE_USAGE_STORAGE_BIT;
    // The weather has a volume of its own for that: here is only the depth over the ground.
    const bool weather = field_.style().name == clouds::kWeather.name;
    sun_depth_ = g.create_image(
        weather ? volume(VK_FORMAT_R16_SFLOAT, VIPER_WEATHER_GROUND_SIZE, 1, kWritten)
                : volume(VK_FORMAT_R16_SFLOAT, VIPER_CLOUDS_SUN_SIZE, kSunLayers, kWritten),
        "cloud sun depth");
    openness_ =
        g.create_image(volume(VK_FORMAT_R8G8_UNORM, VIPER_CLOUDS_OPEN_SIZE, kOpenLayers, kWritten),
                       "cloud openness");
    ImageDesc shade;
    shade.format = VK_FORMAT_R8G8B8A8_UNORM;
    const std::uint32_t shade_size = weather ? VIPER_WEATHER_GROUND_SIZE : VIPER_CLOUDS_SHADE_SIZE;
    shade.extent = {shade_size, shade_size, 1};
    shade.usage = VK_IMAGE_USAGE_SAMPLED_BIT | kWritten;
    shade_ = g.create_image(shade, "cloud shade");
    light_set_ = ctx_.allocate(light_set_layout_);
    if (sun_depth_.image == VK_NULL_HANDLE || openness_.image == VK_NULL_HANDLE ||
        shade_.image == VK_NULL_HANDLE || light_set_ == VK_NULL_HANDLE) {
        VIPER_LOG_ERROR("render", "clouds: cannot create the light volumes");
        return false;
    }
    // Ready before the first frame: filled in the same submission as their first transition, the
    // lower layers of the sun's depth stayed empty (RTX 5090, driver 620.85).
    g.submit_now([&](VkCommandBuffer cmd) {
        for (const Image* i : {&sun_depth_, &openness_, &shade_}) {
            image_barrier(cmd, i->image, VK_IMAGE_ASPECT_COLOR_BIT, VK_IMAGE_LAYOUT_UNDEFINED,
                          VK_IMAGE_LAYOUT_GENERAL, VK_PIPELINE_STAGE_2_NONE, VK_ACCESS_2_NONE,
                          VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
                          VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT);
        }
    });
    for (Image* i : {&sun_depth_, &openness_, &shade_}) {
        i->layout = VK_IMAGE_LAYOUT_GENERAL;
        i->stage = VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT;
        i->access = VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT;
    }
    constexpr VkDescriptorType kTexture = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
    constexpr VkDescriptorType kStorage = VK_DESCRIPTOR_TYPE_STORAGE_IMAGE;
    constexpr VkImageLayout kRead = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
    DescriptorWriter()
        .image(0, kTexture, shape_.view, kRead, field_sampler_)
        .image(1, kTexture, map_.view, kRead, field_sampler_)
        .image(2, kTexture, detail_.view, kRead, detail_sampler_)
        .image(3, kStorage, sun_depth_.view, VK_IMAGE_LAYOUT_GENERAL)
        .image(4, kStorage, openness_.view, VK_IMAGE_LAYOUT_GENERAL)
        .image(5, kTexture, sun_depth_.view, kRead, field_sampler_)
        .image(6, kStorage, shade_.view, VK_IMAGE_LAYOUT_GENERAL)
        .write(ctx_.device(), light_set_);
    sun_pipe_ = create_compute_pipeline(g, "clouds_sun.comp", light_layout_);
    open_pipe_ = create_compute_pipeline(g, "clouds_open.comp", light_layout_);
    const bool veiled = field_.style().name == clouds::kWeather.name;
    shade_pipe_ = create_compute_pipeline(
        g, veiled ? "clouds_shade.comp+VEILED" : "clouds_shade.comp", light_layout_);
    return sun_pipe_ != VK_NULL_HANDLE && open_pipe_ != VK_NULL_HANDLE &&
           shade_pipe_ != VK_NULL_HANDLE;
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
    const std::string variant{volumes().variant};
    const std::string march = "clouds_march.frag" + variant;
    const std::string march_after = "clouds_march_after_sheets.frag" + variant;
    // Cloud Lab's have no far view, so its parts are never drawn.
    const std::string parts = lab_ ? "" : variant;
    const std::string near = "clouds_near.frag" + parts;
    const std::string near_after = "clouds_near_after_sheets.frag" + parts;
    const std::string far = "clouds_far.frag" + parts;
    d.fragment = march;
    p.march = create_graphics_pipeline(ctx_.gpu(), d);
    d.fragment = near;
    p.near = create_graphics_pipeline(ctx_.gpu(), d);
    d.fragment = near_after;
    p.near_after = create_graphics_pipeline(ctx_.gpu(), d);
    d.fragment = "clouds_far_and_sheets_behind.frag";
    p.far_and_behind = create_graphics_pipeline(ctx_.gpu(), d);
    d.view_mask = 0;
    d.fragment = far;
    p.far = create_graphics_pipeline(ctx_.gpu(), d);
    d.view_mask = format.view_mask();
    d.fragment = "clouds_sheets_before.frag";
    p.before = create_graphics_pipeline(ctx_.gpu(), d);
    d.fragment = march_after;
    p.march_after = create_graphics_pipeline(ctx_.gpu(), d);
    d.fragment = "clouds_sheets_behind.frag";
    p.behind = create_graphics_pipeline(ctx_.gpu(), d);
    d.vertex = "fullscreen.vert";
    d.layout = layout_;
    d.view_mask = 0;
    d.fragment = "clouds_far_keep.frag";
    p.far_keep = create_graphics_pipeline(ctx_.gpu(), d);
    d.view_mask = format.view_mask();
    d.color_formats = {kMarchFormat};
    d.fragment = "clouds_smooth.frag";
    p.smooth = create_graphics_pipeline(ctx_.gpu(), d);
    // Over the scene colour: radiance + scene * transmittance (the shader writes 1 - transmittance
    // as alpha, premultiplied blend), colour channels only so the scene's alpha, the HUD mask,
    // stays.
    d.fragment = "clouds_upsample.frag";
    d.color_formats = {format.color};
    d.blend = GraphicsPipelineDesc::Blend::Premultiplied;
    d.write_masks = {kRgb};
    p.upsample = create_graphics_pipeline(ctx_.gpu(), d);
    d.fragment = weather_ ? "clouds_upsample.frag+VEILS" : "clouds_upsample.frag+FAR";
    p.upsample_far = create_graphics_pipeline(ctx_.gpu(), d);
    const bool built = p.march != VK_NULL_HANDLE && p.before != VK_NULL_HANDLE &&
                       p.march_after != VK_NULL_HANDLE && p.behind != VK_NULL_HANDLE &&
                       p.far != VK_NULL_HANDLE && p.far_keep != VK_NULL_HANDLE &&
                       p.near != VK_NULL_HANDLE && p.near_after != VK_NULL_HANDLE &&
                       p.far_and_behind != VK_NULL_HANDLE && p.smooth != VK_NULL_HANDLE &&
                       p.upsample != VK_NULL_HANDLE && p.upsample_far != VK_NULL_HANDLE;
    pipes_.add(format, p);
    return built;
}

void CloudsPass::retain_pipelines(std::span<const TargetFormat> used) {
    pipes_.retain(ctx_.gpu(), used);
}

void CloudsPass::extract(const Scene& scene, std::span<const CullView> /*cull*/,
                         std::uint32_t /*slot*/) {
    settings_ = scene.settings;
    sun_ = sim::normalized(scene.sun_dir);
    if (!scene.views.empty()) {
        const sim::geo::Geodetic at = sim::geo::to_geodetic(scene.views[0].eye);
        const sim::geo::NedFrame ned = sim::geo::ned_frame(at.latitude, at.longitude);
        field_sun_ = clouds::field_sun(sun_, -ned.down);
    }
}

std::array<float, 4> CloudsPass::layer() const {
    constexpr float kCellM = VIPER_CLOUDS_TILE_M / static_cast<float>(VIPER_CLOUDS_SHAPE_SIZE);
    const clouds::FieldStyle& style = field_.style();
    return {style.base, weather_ ? weather_->height() : style.thickness,
            static_cast<float>(field_.shape_layers()) * kCellM, 0.0F};
}

void CloudsPass::add_map_pass(PrepareContext& ctx) {
    Gpu& g = ctx_.gpu();
    const clouds::CloudField::Map there = field_.map(settings_.clouds_coverage);
    Buffer staging = g.create_buffer(there.clouds.size() + there.lanes.size(),
                                     VK_BUFFER_USAGE_TRANSFER_SRC_BIT, true, "cloud map staging");
    if (staging.mapped == nullptr) {
        g.destroy(staging);
        VIPER_LOG_ERROR("render", "clouds: no memory for a new map, the coverage stays");
        return;
    }
    auto* bytes = static_cast<std::uint8_t*>(staging.mapped);
    std::copy(there.clouds.begin(), there.clouds.end(), bytes);
    std::copy(there.lanes.begin(), there.lanes.end(), bytes + there.clouds.size());
    ctx.graph.add_pass(
        "clouds map", {{&map_, Use::TransferDst}, {&lanes_, Use::TransferDst}},
        [this, buffer = staging.buffer, lanes_at = there.clouds.size()](PassContext& c) {
            const auto copy = [&](const Image& image, VkDeviceSize offset) {
                VkBufferImageCopy r{};
                r.bufferOffset = offset;
                r.imageSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 0, 1};
                r.imageExtent = image.extent;
                vkCmdCopyBufferToImage(c.cmd, buffer, image.image,
                                       VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, 1, &r);
            };
            copy(map_, 0);
            copy(lanes_, lanes_at);
        });
    g.destroy_later(staging);
}

void CloudsPass::add_sun_pass(PrepareContext& ctx, std::uint32_t layer_index) {
    gpu::CloudLightPush push{};
    const std::array<float, 4> l = layer();
    push.layer = {l[0], l[1], l[2], l[3]};
    push.first = static_cast<int>(layer_index);
    ctx.graph.add_pass("clouds light",
                       {{&shape_, Use::SampledCompute},
                        {&map_, Use::SampledCompute},
                        {&sun_depth_, Use::StorageReadWrite}},
                       [this, push, frame_set = ctx.frame_set](PassContext& c) {
                           const VkDescriptorSet sets[] = {frame_set, light_set_};
                           vkCmdBindPipeline(c.cmd, VK_PIPELINE_BIND_POINT_COMPUTE, sun_pipe_);
                           vkCmdBindDescriptorSets(c.cmd, VK_PIPELINE_BIND_POINT_COMPUTE,
                                                   light_layout_, 0, 2, sets, 0, nullptr);
                           vkCmdPushConstants(c.cmd, light_layout_, VK_SHADER_STAGE_ALL, 0,
                                              sizeof(push), &push);
                           constexpr std::uint32_t kGroups = VIPER_CLOUDS_SUN_SIZE / 8;
                           vkCmdDispatch(c.cmd, kGroups, kGroups, 1);
                           c.dispatch_groups += std::uint64_t{kGroups} * kGroups;
                       });
}

void CloudsPass::add_open_pass(PrepareContext& ctx, std::uint32_t first, std::uint32_t count) {
    gpu::CloudLightPush push{};
    const std::array<float, 4> l = layer();
    push.layer = {l[0], l[1], l[2], l[3]};
    push.first = static_cast<int>(first);
    ctx.graph.add_pass("clouds light",
                       {{&shape_, Use::SampledCompute},
                        {&map_, Use::SampledCompute},
                        {&sun_depth_, Use::SampledCompute},
                        {&openness_, Use::StorageWrite}},
                       [this, push, count, frame_set = ctx.frame_set](PassContext& c) {
                           const VkDescriptorSet sets[] = {frame_set, light_set_};
                           vkCmdBindPipeline(c.cmd, VK_PIPELINE_BIND_POINT_COMPUTE, open_pipe_);
                           vkCmdBindDescriptorSets(c.cmd, VK_PIPELINE_BIND_POINT_COMPUTE,
                                                   light_layout_, 0, 2, sets, 0, nullptr);
                           vkCmdPushConstants(c.cmd, light_layout_, VK_SHADER_STAGE_ALL, 0,
                                              sizeof(push), &push);
                           constexpr std::uint32_t kGroups = VIPER_CLOUDS_OPEN_SIZE / 8;
                           vkCmdDispatch(c.cmd, kGroups, kGroups, count);
                           c.dispatch_groups += std::uint64_t{kGroups} * kGroups * count;
                       });
}

void CloudsPass::add_shade_pass(PrepareContext& ctx) {
    gpu::CloudLightPush push{};
    const std::array<float, 4> l = layer();
    push.layer = {l[0], l[1], l[2], l[3]};
    write_veils(push.veils);
    ctx.graph.add_pass("clouds light",
                       {{&detail_, Use::SampledCompute},
                        {&sun_depth_, Use::SampledCompute},
                        {&shade_, Use::StorageWrite}},
                       [this, push, frame_set = ctx.frame_set](PassContext& c) {
                           const VkDescriptorSet sets[] = {frame_set, light_set_};
                           vkCmdBindPipeline(c.cmd, VK_PIPELINE_BIND_POINT_COMPUTE, shade_pipe_);
                           vkCmdBindDescriptorSets(c.cmd, VK_PIPELINE_BIND_POINT_COMPUTE,
                                                   light_layout_, 0, 2, sets, 0, nullptr);
                           vkCmdPushConstants(c.cmd, light_layout_, VK_SHADER_STAGE_ALL, 0,
                                              sizeof(push), &push);
                           const std::uint32_t groups = shade_.extent.width / 8;
                           vkCmdDispatch(c.cmd, groups, groups, 1);
                           c.dispatch_groups += std::uint64_t{groups} * groups;
                       });
    shaded_by_ = settings_.clouds_sheets;
}

void CloudsPass::write_veils(std::span<gpu::vec4> veils) const {
    for (std::size_t i = 0; weather_ && i < veils.size(); ++i) {
        const std::array<float, 4>& v = weather_->veil_numbers()[i];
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
    }
}

void CloudsPass::prepare(PrepareContext& ctx) {
    ++frame_;
    if (!ok_ || !settings_.clouds_on) {
        return;
    }
    if (lab_) {
        constexpr int kParts = CloudsLab::kLightParts;
        constexpr double kFar = 1.4e-3;  // one minus the cosine of three degrees
        if (!lit_ || apart(sun_, lit_by_) > kFar) {
            lab_->add_light_pass(ctx, sun_depth_, layer(), 0, kParts);
            add_shade_pass(ctx);
            lit_ = true;
            lit_by_ = sun_;
            next_layer_ = 0;
        } else if (next_layer_ > 0 || apart(sun_, lit_by_) > kSunJump) {
            // A part of it in each frame, or every such round would show as a jerk.
            lab_->add_light_pass(ctx, sun_depth_, layer(), static_cast<int>(next_layer_), 1);
            lit_by_ = sun_;
            next_layer_ = (next_layer_ + 1) % kParts;
            if (next_layer_ == 0) {
                add_shade_pass(ctx);
            }
        } else if (settings_.clouds_sheets != shaded_by_) {
            add_shade_pass(ctx);
        }
        return;
    }
    if (weather_) {
        unsettled_ = weather_->throwing() ? kFarTurns + 1 : std::max(unsettled_ - 1, 0);
        constexpr int kParts = CloudsWeather::kLightParts;
        const auto light = [&](int first, int parts) {
            weather_->add_light_pass(ctx, field_sun_, sun_depth_, first, parts);
        };
        const double moved = lit_ ? apart(sun_, lit_by_) : 1.0;
        constexpr double kFar = 1.4e-3;  // one minus the cosine of three degrees
        if (moved > kFar) {
            light(0, kParts);
            add_shade_pass(ctx);
            lit_ = true;
            lit_by_ = sun_;
            next_layer_ = 0;
        } else if (weather_->throwing()) {
            weather_->add_thrown_pass(ctx, field_sun_, 0);
        } else if (next_layer_ > 0 || moved > (weather_->glows() ? kGlowSunJump : kSunJump)) {
            // A part in each frame, or every such round would show as a jerk.
            const int part = static_cast<int>(next_layer_);
            if (part < kParts) {
                light(part, 1);
            } else {
                weather_->add_thrown_pass(ctx, field_sun_, part - kParts);
            }
            lit_by_ = part == 0 ? sun_ : lit_by_;
            const int all = kParts + (weather_->glows() ? CloudsWeather::kThrownSlices : 0);
            next_layer_ = static_cast<std::uint32_t>((part + 1) % all);
            if (part + 1 == kParts) {
                add_shade_pass(ctx);
            }
        } else if (settings_.clouds_sheets != shaded_by_) {
            add_shade_pass(ctx);
        }
        return;
    }
    if (settings_.clouds_coverage != coverage_) {
        coverage_ = settings_.clouds_coverage;
        add_map_pass(ctx);
        lit_ = false;
    }
    if (!lit_ || apart(sun_, lit_by_) > kSunJump) {
        for (std::uint32_t l = kSunLayers; l-- > 0;) {
            add_sun_pass(ctx, l);
        }
        add_open_pass(ctx, 0, kOpenLayers);
        add_shade_pass(ctx);
        lit_ = true;
        lit_by_ = sun_;
        next_layer_ = 0;
        return;
    }
    if (settings_.clouds_sheets != shaded_by_) {
        add_shade_pass(ctx);
    }
    // In one round, 48 frames, the sun moves by so little that no pixel changes by a visible step.
    if (next_layer_ == 0) {
        if (apart(sun_, lit_by_) < kSunStill) {
            return;
        }
        lit_by_ = sun_;
    }
    if (next_layer_ < kSunLayers) {
        add_sun_pass(ctx, kSunLayers - 1 - next_layer_);
    } else {
        add_open_pass(ctx, next_layer_ - kSunLayers, 1);
        if (next_layer_ == kSunLayers) {
            add_shade_pass(ctx);
        }
    }
    next_layer_ = (next_layer_ + 1) % (kSunLayers + kOpenLayers);
}

void CloudsPass::release(ViewImages& v) {
    ctx_.gpu().destroy_later(v.march);
    ctx_.gpu().destroy_later(v.between);
    ctx_.gpu().destroy_later(v.far_new);
    ctx_.gpu().destroy_later(v.far_new_distance);
    v.far_frame = 0;
    for (std::size_t i = 0; i < 2; ++i) {
        ctx_.gpu().destroy_later(v.distance[i]);
        ctx_.gpu().destroy_later(v.smooth[i]);
        ctx_.gpu().destroy_later(v.far[i]);
        ctx_.gpu().destroy_later(v.far_distance[i]);
    }
    for (std::size_t slot = 0; slot < v.sets.size(); ++slot) {
        ctx_.gpu().destroy_later(v.history[slot]);
        ctx_.gpu().destroy_later(v.far_block[slot]);
        for (auto* sets : {&v.march_sets[slot], &v.behind_sets[slot], &v.sets[slot],
                           &v.far_sets[slot], &v.final_sets[slot]}) {
            for (VkDescriptorSet& set : *sets) {
                ctx_.free_later(set);
            }
        }
    }
    v.last_cameras.clear();
}

CloudsPass::ViewImages* CloudsPass::images_for(std::string_view name, ViewTarget& target,
                                               VkExtent2D march_extent, std::uint32_t far_size) {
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
    desc.format = kDistanceFormat;
    found->between = g.create_image(desc, std::format("clouds distance between ({})", name));
    bool made = found->march.image != VK_NULL_HANDLE && found->between.image != VK_NULL_HANDLE;
    for (std::size_t i = 0; i < 2; ++i) {
        desc.format = kMarchFormat;
        found->smooth[i] = g.create_image(desc, std::format("clouds smooth {} ({})", i, name));
        desc.format = kDistanceFormat;
        found->distance[i] = g.create_image(desc, std::format("clouds distance {} ({})", i, name));
        made = made && found->smooth[i].image != VK_NULL_HANDLE &&
               found->distance[i].image != VK_NULL_HANDLE;
    }
    if (far_size > 0) {
        const auto image = [&](Image& to, VkFormat format, std::uint32_t side) {
            ImageDesc d = desc;
            d.layers = 1;
            d.format = format;
            d.extent = {side, side, 1};
            to = g.create_image(d, std::format("clouds far view ({})", name));
            made = made && to.image != VK_NULL_HANDLE;
        };
        image(found->far_new, kMarchFormat, far_size / VIPER_CLOUDS_FAR_APART);
        image(found->far_new_distance, kDistanceFormat, far_size / VIPER_CLOUDS_FAR_APART);
        for (std::size_t i = 0; i < 2; ++i) {
            image(found->far[i], kMarchFormat, far_size);
            image(found->far_distance[i], kDistanceFormat, far_size);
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
            found->behind_sets[slot][turn] = ctx_.allocate(march_set_layout_);
            found->sets[slot][turn] = ctx_.allocate(set_layout_);
            found->far_sets[slot][turn] = ctx_.allocate(set_layout_);
            found->final_sets[slot][turn] = ctx_.allocate(set_layout_);
            made = made && found->march_sets[slot][turn] != VK_NULL_HANDLE &&
                   found->behind_sets[slot][turn] != VK_NULL_HANDLE &&
                   found->sets[slot][turn] != VK_NULL_HANDLE &&
                   found->far_sets[slot][turn] != VK_NULL_HANDLE &&
                   found->final_sets[slot][turn] != VK_NULL_HANDLE;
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
    const Volumes read = volumes();
    for (std::size_t slot = 0; slot < found->sets.size(); ++slot) {
        for (std::size_t turn = 0; turn < 2; ++turn) {
            // Without a far view any image will do in its place: nothing reads it.
            const bool with_far = far_size > 0;
            const Image& far_image = with_far ? found->far[turn] : found->march;
            const Image& far_distance = with_far ? found->far_distance[turn] : found->between;
            // `before`, `far`: what the step before wrote.
            const auto write_march = [&](VkDescriptorSet set, const Image& before,
                                         const Image& far) {
                DescriptorWriter()
                    .image(0, kTexture, read.shape->view, kRead, field_sampler_)
                    .image(1, kTexture, weather_ ? weather_->soft.view : map_.view, kRead,
                           field_sampler_)
                    .image(2, kTexture, read.detail->view, kRead, detail_sampler_)
                    .image(4, kTexture, read.open->view, kRead, field_sampler_)
                    .image(5, kTexture, read.sun->view, kRead, field_sampler_)
                    .image(6, kTexture, depth_view, kRead, nearest_)
                    .image(7, kTexture, before.view, kRead, nearest_)
                    .image(8, kTexture, far.view, kRead, nearest_)
                    .image(9, kTexture, far_image.view, kRead, nearest_)
                    .image(10, kTexture, read.lanes->view, kRead, nearest_)
                    .buffer(11, VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER, found->far_block[slot])
                    .image(12, kTexture, weather_ ? weather_->veils.view : before.view, kRead,
                           weather_ ? veil_sampler_ : nearest_)
                    .image(13, kTexture, far_distance.view, kRead, nearest_)
                    .write(ctx_.device(), set);
            };
            write_march(found->march_sets[slot][turn], found->march, found->distance[turn]);
            write_march(found->behind_sets[slot][turn], found->smooth[turn], found->between);
            DescriptorWriter()
                .image(6, kTexture, depth_view, kRead, nearest_)
                .image(7, kTexture, found->march.view, kRead, ctx_.linear_clamp())
                .image(8, kTexture, found->distance[turn].view, kRead, nearest_)
                .image(9, kTexture, found->smooth[turn].view, kRead, nearest_)
                .buffer(11, VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER, found->history[slot])
                .image(12, kTexture, found->smooth[1 - turn].view, kRead, ctx_.linear_clamp())
                .image(13, kTexture, found->distance[1 - turn].view, kRead, nearest_)
                .write(ctx_.device(), found->sets[slot][turn]);
            if (with_far) {
                DescriptorWriter()
                    .image(6, kTexture, depth_view, kRead, nearest_)
                    .image(7, kTexture, found->far_new.view, kRead, nearest_)
                    .image(8, kTexture, found->far_new_distance.view, kRead, nearest_)
                    .image(9, kTexture, found->far_new.view, kRead, nearest_)
                    .buffer(11, VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER, found->far_block[slot])
                    .image(12, kTexture, found->far[1 - turn].view, kRead, ctx_.linear_clamp())
                    .image(13, kTexture, found->far_distance[1 - turn].view, kRead, nearest_)
                    .write(ctx_.device(), found->far_sets[slot][turn]);
                DescriptorWriter()
                    .image(6, kTexture, depth_view, kRead, nearest_)
                    .image(7, kTexture, found->far[turn].view, kRead, ctx_.linear_clamp())
                    .image(8, kTexture, found->between.view, kRead, nearest_)
                    .image(9, kTexture, found->smooth[turn].view, kRead, nearest_)
                    .buffer(11, VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER, found->far_block[slot])
                    .image(12, kTexture, weather_ ? weather_->veils.view : found->far[turn].view,
                           kRead, weather_ ? veil_sampler_ : ctx_.linear_clamp())
                    .image(13, kTexture, found->far_distance[turn].view, kRead, nearest_)
                    .write(ctx_.device(), found->final_sets[slot][turn]);
            }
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
    // The far view has collected the cumulus already.
    known = known && (v.far_size == 0 || clouds::any_sheet(settings_.clouds_sheets));
    h.keep.x = known ? static_cast<float>(std::clamp(settings_.clouds_keep, 0.0, 0.98)) : 0.0F;
    std::memcpy(v.history[slot].mapped, &h, sizeof h);
    v.last_cameras.assign(cameras.begin(), cameras.end());
    v.last_frame = frame_;
}

void CloudsPass::write_far(ViewImages& v, std::span<const SceneView> cameras, std::uint32_t slot) {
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
              style().name == clouds::kWeather.name ? 1.0e-3F * style().weather.soft : 0.0F};
    write_veils(b.veils);
    if (weather_) {
        const std::array<float, 4>& air = weather_->air();
        b.air = {air[0], air[1], air[2], air[3]};
        // Two closed decks, seen from between them, meet at the horizon: sky would show there if
        // they faded before.
        const float reach = 1.0e3F * style().weather.reach;
        b.reach = {reach, (reach < 1.0e3F * clouds::kFarthestReach ? 0.35F : 0.92F) * reach,
                   clouds::lid_over(style().weather), 0.0F};
    }
    std::memcpy(v.far_block[slot].mapped, &b, sizeof b);
}

void CloudsPass::add_resolved_passes(ResolvedContext& rc) {
    ViewTarget& t = rc.target;
    if (!ok_ || !settings_.clouds_on || !t.valid()) {
        return;
    }
    const Pipes* pipes = pipes_.find(t.format);
    if (pipes == nullptr) {
        return;
    }
    if (pipes->march == VK_NULL_HANDLE || pipes->before == VK_NULL_HANDLE ||
        pipes->march_after == VK_NULL_HANDLE || pipes->behind == VK_NULL_HANDLE ||
        pipes->far == VK_NULL_HANDLE || pipes->far_keep == VK_NULL_HANDLE ||
        pipes->near == VK_NULL_HANDLE || pipes->near_after == VK_NULL_HANDLE ||
        pipes->far_and_behind == VK_NULL_HANDLE || pipes->smooth == VK_NULL_HANDLE ||
        pipes->upsample == VK_NULL_HANDLE || pipes->upsample_far == VK_NULL_HANDLE) {
        return;
    }
    const clouds::QualityNumbers quality =
        settings_.clouds_tuned.value_or(clouds::quality_numbers(settings_.clouds_quality));
    const double scale =
        clouds::effective_scale(settings_.clouds_march_scale, settings_.clouds_quality);
    const clouds::Extent2 target{t.extent.width, t.extent.height};
    clouds::Extent2 size = clouds::march_extent(target, scale);
    if (t.format.views > 1) {
        std::array<Fov, kMaxViews> fovs{};
        for (std::size_t i = 0; i < rc.cameras.size(); ++i) {
            fovs[i] = rc.cameras[i].fov;
        }
        size =
            clouds::march_extent_by_angle(target, std::span{fovs}.first(rc.cameras.size()), scale);
    }
    // As many pixels as this over the eye's, and it is as fine as the middle of the eye's image: it
    // is even in angle and holds what is seen across the corners and the room.
    constexpr double kFarWide = 1.15;
    const bool with_far =
        !lab_ && settings_.clouds_far_view && quality.near_steps > 0 && rc.name == "main";
    const auto far_pixels = static_cast<std::uint32_t>(
        kFarWide * static_cast<double>(quality.far_scale) * target.width);
    const std::uint32_t far_size =
        with_far ? far_pixels / VIPER_CLOUDS_FAR_APART * VIPER_CLOUDS_FAR_APART : 0;
    ViewImages* v = images_for(rc.name, t, {size.width, size.height}, far_size);
    if (v == nullptr) {
        return;
    }

    v->turn = 1 - v->turn;
    write_history(*v, rc.cameras, rc.slot);
    write_far(*v, rc.cameras, rc.slot);
    Image* const distance = &v->distance[v->turn];
    Image* const smooth = &v->smooth[v->turn];

    const std::array<float, 4> l = layer();
    gpu::CloudsPush push{};
    push.layer = {l[0], l[1], l[2], t.format.views > 1 ? 1.0F : 0.0F};
    push.near_plane = static_cast<float>(settings_.near_plane);
    push.march_width = static_cast<float>(size.width);
    push.samples =
        static_cast<int>(clouds::effective_steps(settings_.clouds_steps, settings_.clouds_quality));
    push.sun_samples = quality.sun_samples;
    push.step = quality.step;
    push.growth = quality.growth;
    push.sun_reach = quality.sun_reach;
    push.detail = quality.detail;
    push.sun_detail = quality.sun_detail;
    push.calm = quality.calm;
    push.sharpen = quality.sharpen;
    push.glow_fade = clouds::glow_fade(settings_.clouds_scatter);

    gpu::CloudsPush near_push = push;
    if (settings_.clouds_steps == 0) {
        near_push.samples = static_cast<int>(quality.near_steps);
    }
    const VkDescriptorSet set = v->sets[rc.slot][v->turn];
    const std::string suffix = rc.name == "main" ? "" : std::format(" ({})", rc.name);
    // One fullscreen triangle into `images`, for every eye in `view_mask`.
    const auto draw = [frame_set = rc.frame_set](PassContext& c, VkPipelineLayout layout,
                                                 VkDescriptorSet set, VkPipeline pipe,
                                                 VkExtent2D extent, std::span<Image* const> images,
                                                 VkAttachmentLoadOp load, std::uint32_t view_mask,
                                                 const gpu::CloudsPush& push) {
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
        ri.renderArea = {{0, 0}, extent};
        ri.layerCount = 1;
        ri.viewMask = view_mask;
        ri.colorAttachmentCount = static_cast<std::uint32_t>(images.size());
        ri.pColorAttachments = colors.data();
        vkCmdBeginRendering(c.cmd, &ri);
        set_viewport(c.cmd, extent);
        const VkDescriptorSet sets[] = {frame_set, set};
        vkCmdBindPipeline(c.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, pipe);
        vkCmdBindDescriptorSets(c.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, layout, 0, 2, sets, 0,
                                nullptr);
        vkCmdPushConstants(c.cmd, layout, VK_SHADER_STAGE_ALL, 0, sizeof(push), &push);
        vkCmdDraw(c.cmd, 3, 1, 0, 0);
        ++c.draws;
        vkCmdEndRendering(c.cmd);
    };

    Image* depth = &t.resolved_depth();
    // One step of the march: `pipe` reads what the step before wrote, if any, and writes `image`
    // and `far`.
    const auto march = [&](std::string_view step, VkPipeline pipe, std::vector<Image*> before,
                           Image* image, Image* far, VkDescriptorSet with,
                           const gpu::CloudsPush& numbers, std::uint32_t mask) {
        const Volumes read = volumes();
        std::vector<ImageUse> uses{{depth, Use::SampledGraphics},
                                   {read.shape, Use::SampledGraphics},
                                   {weather_ ? &weather_->soft : &map_, Use::SampledGraphics},
                                   {read.lanes, Use::SampledGraphics},
                                   {read.detail, Use::SampledGraphics},
                                   {read.sun, Use::SampledGraphics},
                                   {read.open, Use::SampledGraphics},
                                   {image, Use::ColorWrite},
                                   {far, Use::ColorWrite}};
        for (Image* b : before) {
            uses.push_back({b, Use::SampledGraphics});
        }
        std::vector<BufferAccess> buffers;
        atmosphere_.table_uses(uses, buffers);  // haze, transmittance and sky irradiance
        rc.graph.add_pass(
            std::format("clouds {}{}", step, suffix), std::move(uses), std::move(buffers),
            [image, far, draw, pipe, with, numbers, mask, layout = march_layout_,
             extent = VkExtent2D{image->extent.width, image->extent.height}](PassContext& c) {
                Image* const images[] = {image, far};
                // Every pixel is written.
                draw(c, layout, with, pipe, extent, images, VK_ATTACHMENT_LOAD_OP_DONT_CARE, mask,
                     numbers);
            });
    };
    // Lays the clouds over the scene.
    Image* const color = &t.color;
    const auto last_step = [&](VkPipeline pipe, VkDescriptorSet with, std::vector<Image*> read) {
        std::vector<ImageUse> uses{{depth, Use::SampledGraphics}, {color, Use::ColorWrite}};
        for (Image* r : read) {
            uses.push_back({r, Use::SampledGraphics});
        }
        rc.graph.add_pass("clouds upsample" + suffix, std::move(uses),
                          [color, draw, with, eyes = t.format.view_mask(), push, pipe,
                           layout = layout_, extent = t.extent](PassContext& c) {
                              Image* const images[] = {color};
                              draw(c, layout, with, pipe, extent, images,
                                   VK_ATTACHMENT_LOAD_OP_LOAD, eyes, push);
                          });
    };
    const VkDescriptorSet first = v->march_sets[rc.slot][v->turn];
    const std::uint32_t eyes = t.format.view_mask();
    const bool sheets = clouds::any_sheet(settings_.clouds_sheets);
    if (sheets) {
        march("sheets before", pipes->before, {}, &v->march, distance, first, push, eyes);
    }
    std::vector<Image*> before;
    if (sheets) {
        before = {&v->march, distance};
    }
    // This frame's smoothed image is not made yet: until then it holds the step in the middle.
    const std::vector<Image*> middle{smooth, &v->between};
    const VkDescriptorSet second = v->behind_sets[rc.slot][v->turn];
    if (with_far) {
        Image* const far = &v->far[v->turn];
        Image* const far_distance = &v->far_distance[v->turn];
        march("march", sheets ? pipes->near_after : pipes->near, before, smooth, &v->between, first,
              near_push, eyes);
        march("far", pipes->far, middle, &v->far_new, &v->far_new_distance, second, push, 0);
        rc.graph.add_pass(
            "clouds far keep" + suffix,
            {{&v->far_new, Use::SampledGraphics},
             {&v->far_new_distance, Use::SampledGraphics},
             {&v->far[1 - v->turn], Use::SampledGraphics},
             {&v->far_distance[1 - v->turn], Use::SampledGraphics},
             {far, Use::ColorWrite},
             {far_distance, Use::ColorWrite}},
            [far, far_distance, draw, push, layout = layout_, pipe = pipes->far_keep,
             with = v->far_sets[rc.slot][v->turn], size = v->far_size](PassContext& c) {
                Image* const images[] = {far, far_distance};
                draw(c, layout, with, pipe, {size, size}, images, VK_ATTACHMENT_LOAD_OP_DONT_CARE,
                     0, push);
            });
        if (!sheets) {
            last_step(pipes->upsample_far, v->final_sets[rc.slot][v->turn],
                      {smooth, &v->between, far, far_distance});
            return;
        }
        march("sheets behind", pipes->far_and_behind, {smooth, &v->between, far, far_distance},
              &v->march, distance, second, push, eyes);
    } else if (sheets) {
        march("march", pipes->march_after, before, smooth, &v->between, first, push, eyes);
        march("sheets behind", pipes->behind, middle, &v->march, distance, second, push, eyes);
    } else {
        march("march", pipes->march, {}, &v->march, distance, first, push, eyes);
    }
    rc.graph.add_pass(
        "clouds smooth" + suffix,
        {{&v->march, Use::SampledGraphics},
         {distance, Use::SampledGraphics},
         {&v->smooth[1 - v->turn], Use::SampledGraphics},
         {&v->distance[1 - v->turn], Use::SampledGraphics},
         {smooth, Use::ColorWrite}},
        [v, smooth, draw, set, eyes, push, layout = layout_, pipe = pipes->smooth](PassContext& c) {
            Image* const images[] = {smooth};
            draw(c, layout, set, pipe, v->march_extent, images, VK_ATTACHMENT_LOAD_OP_DONT_CARE,
                 eyes, push);
        });
    last_step(pipes->upsample, set, {smooth, distance});
}

}  // namespace viper::render
