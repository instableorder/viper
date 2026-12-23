#include "clouds_pass.hpp"

#include "shader_types.hpp"

#include <viper/core/log.hpp>
#include <viper/render/clouds.hpp>

#include <algorithm>
#include <cstring>
#include <format>
#include <utility>

namespace viper::render {

namespace {

constexpr VkFormat kMarchFormat = VK_FORMAT_R16G16B16A16_SFLOAT;
constexpr VkFormat kDistanceFormat = VK_FORMAT_R32_SFLOAT;
constexpr VkColorComponentFlags kRgb =
    VK_COLOR_COMPONENT_R_BIT | VK_COLOR_COMPONENT_G_BIT | VK_COLOR_COMPONENT_B_BIT;

VkSampler make_sampler(VkDevice device, VkFilter filter, VkSamplerAddressMode mode,
                       const char* what) {
    VkSamplerCreateInfo sci{};
    sci.sType = VK_STRUCTURE_TYPE_SAMPLER_CREATE_INFO;
    sci.magFilter = filter;
    sci.minFilter = filter;
    sci.mipmapMode = VK_SAMPLER_MIPMAP_MODE_NEAREST;
    sci.addressModeU = mode;
    sci.addressModeV = mode;
    sci.addressModeW = mode;
    sci.maxLod = 0.0F;
    VkSampler s = VK_NULL_HANDLE;
    return vk_ok(vkCreateSampler(device, &sci, nullptr, &s), what) ? s : VK_NULL_HANDLE;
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

CloudsPass::CloudsPass(RenderContext& ctx, Atmosphere& atmosphere)
    : ctx_(ctx), atmosphere_(atmosphere) {
    // One set for both passes: the depth, the noise, the march image and its distances. A
    // pass reads only the bindings its shader uses.
    const BindingDesc bindings[] = {
        {0, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, VK_SHADER_STAGE_FRAGMENT_BIT},
        {1, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, VK_SHADER_STAGE_FRAGMENT_BIT},
        {2, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, VK_SHADER_STAGE_FRAGMENT_BIT},
        {3, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, VK_SHADER_STAGE_FRAGMENT_BIT},
    };
    set_layout_ = create_set_layout(ctx_.gpu(), bindings);
    layout_ = ctx_.pipeline_layout(set_layout_);
    repeat_ = make_sampler(ctx_.device(), VK_FILTER_LINEAR, VK_SAMPLER_ADDRESS_MODE_REPEAT,
                           "vkCreateSampler (clouds noise)");
    nearest_ = make_sampler(ctx_.device(), VK_FILTER_NEAREST, VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE,
                            "vkCreateSampler (clouds)");
    ok_ = set_layout_ != VK_NULL_HANDLE && layout_ != VK_NULL_HANDLE && repeat_ != VK_NULL_HANDLE &&
          nearest_ != VK_NULL_HANDLE && upload_noise();
}

CloudsPass::~CloudsPass() {
    Gpu& g = ctx_.gpu();
    pipes_.destroy_all(g);
    for (auto& v : views_) {
        release(*v);
    }
    g.destroy_later(noise_);
    const VkDevice d = ctx_.device();
    destroy_layout(d, layout_);
    destroy_layout(d, set_layout_);
    for (VkSampler* s : {&repeat_, &nearest_}) {
        if (*s != VK_NULL_HANDLE) {
            vkDestroySampler(d, *s, nullptr);
        }
    }
}

bool CloudsPass::upload_noise() {
    Gpu& g = ctx_.gpu();
    const std::vector<std::uint8_t> bytes =
        clouds::bake_noise(clouds::kNoiseSize, clouds::kNoiseSeed);
    ImageDesc desc;
    desc.format = VK_FORMAT_R8G8B8A8_UNORM;
    desc.extent = {clouds::kNoiseSize, clouds::kNoiseSize, clouds::kNoiseSize};
    desc.type = VK_IMAGE_TYPE_3D;
    desc.view_type = VK_IMAGE_VIEW_TYPE_3D;
    desc.usage = VK_IMAGE_USAGE_SAMPLED_BIT | VK_IMAGE_USAGE_TRANSFER_DST_BIT;
    noise_ = g.create_image(desc, "cloud noise");
    Buffer staging = g.create_buffer(bytes.size(), VK_BUFFER_USAGE_TRANSFER_SRC_BIT, true,
                                     "cloud noise staging");
    if (noise_.image == VK_NULL_HANDLE || staging.mapped == nullptr) {
        g.destroy(staging);
        VIPER_LOG_ERROR("render", "clouds: cannot create the noise volume");
        return false;
    }
    std::memcpy(staging.mapped, bytes.data(), bytes.size());
    constexpr VkImageLayout kDst = VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL;
    constexpr VkImageLayout kRead = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
    g.submit_now([&](VkCommandBuffer cmd) {
        image_barrier(cmd, noise_.image, VK_IMAGE_ASPECT_COLOR_BIT, VK_IMAGE_LAYOUT_UNDEFINED, kDst,
                      VK_PIPELINE_STAGE_2_NONE, VK_ACCESS_2_NONE, VK_PIPELINE_STAGE_2_COPY_BIT,
                      VK_ACCESS_2_TRANSFER_WRITE_BIT);
        VkBufferImageCopy r{};
        r.imageSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 0, 1};
        r.imageExtent = desc.extent;
        vkCmdCopyBufferToImage(cmd, staging.buffer, noise_.image, kDst, 1, &r);
        image_barrier(cmd, noise_.image, VK_IMAGE_ASPECT_COLOR_BIT, kDst, kRead,
                      VK_PIPELINE_STAGE_2_COPY_BIT, VK_ACCESS_2_TRANSFER_WRITE_BIT,
                      VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT, VK_ACCESS_2_SHADER_SAMPLED_READ_BIT);
    });
    g.destroy(staging);
    // submit_now waited: the graph finds the volume readable as it is.
    noise_.layout = kRead;
    noise_.stage = VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT;
    noise_.access = VK_ACCESS_2_SHADER_SAMPLED_READ_BIT;
    return true;
}

bool CloudsPass::create_pipelines(const TargetFormat& format) {
    if (!ok_ || pipes_.contains(format)) {
        return ok_;
    }
    Pipes p;
    GraphicsPipelineDesc d;
    d.vertex = "fullscreen.vert";
    d.layout = layout_;
    d.cull = VK_CULL_MODE_NONE;
    d.depth_test = false;
    d.depth_write = false;
    d.view_mask = format.view_mask();
    d.color_formats = {kMarchFormat, kDistanceFormat};
    d.fragment = "clouds_march.frag";
    p.march_crude = create_graphics_pipeline(ctx_.gpu(), d);
    d.fragment = "clouds_march_target.frag";
    p.march_target = create_graphics_pipeline(ctx_.gpu(), d);
    // Over the scene colour: radiance + scene * transmittance (the shader writes 1 - transmittance
    // as alpha, premultiplied blend), colour channels only so the scene's alpha, the HUD mask,
    // stays.
    d.fragment = "clouds_upsample.frag";
    d.color_formats = {format.color};
    d.blend = GraphicsPipelineDesc::Blend::Premultiplied;
    d.write_masks = {kRgb};
    p.upsample = create_graphics_pipeline(ctx_.gpu(), d);
    const bool built = p.march_crude != VK_NULL_HANDLE && p.march_target != VK_NULL_HANDLE &&
                       p.upsample != VK_NULL_HANDLE;
    pipes_.add(format, p);
    return built;
}

void CloudsPass::retain_pipelines(std::span<const TargetFormat> used) {
    pipes_.retain(ctx_.gpu(), used);
}

void CloudsPass::extract(const Scene& scene, std::span<const CullView> /*cull*/,
                         std::uint32_t /*slot*/) {
    settings_ = scene.settings;
}

void CloudsPass::release(ViewImages& v) {
    ctx_.gpu().destroy_later(v.march);
    ctx_.gpu().destroy_later(v.distance);
    ctx_.free_later(v.set);
}

CloudsPass::ViewImages* CloudsPass::images_for(std::string_view name, ViewTarget& target,
                                               VkExtent2D march_extent) {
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
               found->set != VK_NULL_HANDLE) {
        return found;
    } else {
        release(*found);
    }
    Gpu& g = ctx_.gpu();
    found->target_extent = target.extent;
    found->march_extent = march_extent;
    found->views = target.format.views;
    found->depth_view = depth_view;
    ImageDesc desc;
    desc.extent = {march_extent.width, march_extent.height, 1};
    desc.layers = target.format.views;
    desc.view_type = VK_IMAGE_VIEW_TYPE_2D_ARRAY;
    desc.usage = VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_SAMPLED_BIT;
    desc.format = kMarchFormat;
    found->march = g.create_image(desc, std::format("clouds march ({})", name));
    desc.format = kDistanceFormat;
    found->distance = g.create_image(desc, std::format("clouds distance ({})", name));
    found->set = ctx_.allocate(set_layout_);
    if (found->march.image == VK_NULL_HANDLE || found->distance.image == VK_NULL_HANDLE ||
        found->set == VK_NULL_HANDLE) {
        VIPER_LOG_ERROR("render", "clouds: cannot create the march images of view {}", name);
        release(*found);
        found->views = 0;
        return nullptr;
    }
    constexpr VkImageLayout kRead = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
    DescriptorWriter()
        .image(0, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, depth_view, kRead, nearest_)
        .image(1, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, noise_.view, kRead, repeat_)
        .image(2, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, found->march.view, kRead, nearest_)
        .image(3, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, found->distance.view, kRead, nearest_)
        .write(ctx_.device(), found->set);
    return found;
}

void CloudsPass::add_resolved_passes(ResolvedContext& rc) {
    ViewTarget& t = rc.target;
    if (!ok_ || !t.valid()) {
        return;
    }
    if (t.format.views != 1) {
        // The eyes of a headset are PR 3: each ray must start at its own eye.
        if (!warned_views_) {
            VIPER_LOG_WARN("render", "clouds: not drawn in a view with several cameras yet");
            warned_views_ = true;
        }
        // Drop a flat view's images too: the set points at the old view's
        // depth view, and a recycled handle must not match it when the view
        // comes back flat.
        for (auto& v : views_) {
            if (v->name == rc.name && v->set != VK_NULL_HANDLE) {
                release(*v);
                v->views = 0;
            }
        }
        return;
    }
    const Pipes* pipes = pipes_.find(t.format);
    if (pipes == nullptr) {
        return;
    }
    const clouds::Quality quality = settings_.clouds_quality;
    const VkPipeline march_pipe =
        quality == clouds::Quality::Target ? pipes->march_target : pipes->march_crude;
    const VkPipeline upsample_pipe = pipes->upsample;
    if (march_pipe == VK_NULL_HANDLE || upsample_pipe == VK_NULL_HANDLE) {
        return;
    }
    const clouds::Extent2 size =
        clouds::march_extent({t.extent.width, t.extent.height}, settings_.clouds_march_scale);
    ViewImages* v = images_for(rc.name, t, {size.width, size.height});
    if (v == nullptr) {
        return;
    }

    const clouds::EyeCell eye = clouds::eye_cell(rc.ref_eye);
    const std::array<double, 3> origin = clouds::noise_origin(rc.ref_eye);
    gpu::CloudsPush push{};
    push.noise = {static_cast<float>(origin[0]), static_cast<float>(origin[1]),
                  static_cast<float>(origin[2]), static_cast<float>(settings_.near_plane)};
    push.eye = {eye.remainder[0], eye.remainder[1], eye.remainder[2],
                static_cast<float>(size.width)};
    push.eye_x = eye.metre[0];
    push.eye_y = eye.metre[1];
    push.eye_z = eye.metre[2];
    push.steps = static_cast<int>(clouds::effective_steps(quality, settings_.clouds_steps));
    push.layer = {static_cast<float>(clouds::kBaseHeightM), static_cast<float>(clouds::kThicknessM),
                  static_cast<float>(std::clamp(settings_.clouds_coverage, 0.0, 1.0)), 1.0F};

    const std::string suffix = rc.name == "main" ? "" : std::format(" ({})", rc.name);
    const VkDescriptorSet frame_set = rc.frame_set;
    const VkDescriptorSet set = v->set;
    const VkPipelineLayout layout = layout_;
    const VkExtent2D march_extent = v->march_extent;
    const std::uint32_t view_mask = t.format.view_mask();
    Image* depth = &t.resolved_depth();

    std::vector<ImageUse> uses{{depth, Use::SampledGraphics},
                               {&noise_, Use::SampledGraphics},
                               {&v->march, Use::ColorWrite},
                               {&v->distance, Use::ColorWrite}};
    std::vector<BufferAccess> buffers;
    atmosphere_.table_uses(uses, buffers);  // haze, transmittance and sky irradiance
    rc.graph.add_pass(
        "clouds march" + suffix, std::move(uses), std::move(buffers),
        [v, frame_set, set, layout, march_pipe, march_extent, view_mask, push](PassContext& c) {
            std::array<VkRenderingAttachmentInfo, 2> colors{};
            for (std::size_t i = 0; i < colors.size(); ++i) {
                colors[i].sType = VK_STRUCTURE_TYPE_RENDERING_ATTACHMENT_INFO;
                colors[i].imageView = i == 0 ? v->march.view : v->distance.view;
                colors[i].imageLayout = VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL;
                colors[i].loadOp = VK_ATTACHMENT_LOAD_OP_DONT_CARE;  // every pixel is written
                colors[i].storeOp = VK_ATTACHMENT_STORE_OP_STORE;
            }
            VkRenderingInfo ri{};
            ri.sType = VK_STRUCTURE_TYPE_RENDERING_INFO;
            ri.renderArea = {{0, 0}, march_extent};
            ri.layerCount = 1;
            ri.viewMask = view_mask;
            ri.colorAttachmentCount = 2;
            ri.pColorAttachments = colors.data();
            vkCmdBeginRendering(c.cmd, &ri);
            set_viewport(c.cmd, march_extent);
            const VkDescriptorSet sets[] = {frame_set, set};
            vkCmdBindPipeline(c.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, march_pipe);
            vkCmdBindDescriptorSets(c.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, layout, 0, 2, sets, 0,
                                    nullptr);
            vkCmdPushConstants(c.cmd, layout, VK_SHADER_STAGE_ALL, 0, sizeof(push), &push);
            vkCmdDraw(c.cmd, 3, 1, 0, 0);
            ++c.draws;
            vkCmdEndRendering(c.cmd);
        });

    Image* color = &t.color;
    const VkExtent2D extent = t.extent;
    rc.graph.add_pass(
        "clouds upsample" + suffix,
        {{depth, Use::SampledGraphics},
         {&v->march, Use::SampledGraphics},
         {&v->distance, Use::SampledGraphics},
         {color, Use::ColorWrite}},
        [color, frame_set, set, layout, upsample_pipe, extent, view_mask, push](PassContext& c) {
            VkRenderingAttachmentInfo att{};
            att.sType = VK_STRUCTURE_TYPE_RENDERING_ATTACHMENT_INFO;
            att.imageView = color->view;
            att.imageLayout = VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL;
            att.loadOp = VK_ATTACHMENT_LOAD_OP_LOAD;  // the scene is under the clouds
            att.storeOp = VK_ATTACHMENT_STORE_OP_STORE;
            VkRenderingInfo ri{};
            ri.sType = VK_STRUCTURE_TYPE_RENDERING_INFO;
            ri.renderArea = {{0, 0}, extent};
            ri.layerCount = 1;
            ri.viewMask = view_mask;
            ri.colorAttachmentCount = 1;
            ri.pColorAttachments = &att;
            vkCmdBeginRendering(c.cmd, &ri);
            set_viewport(c.cmd, extent);
            const VkDescriptorSet sets[] = {frame_set, set};
            vkCmdBindPipeline(c.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, upsample_pipe);
            vkCmdBindDescriptorSets(c.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, layout, 0, 2, sets, 0,
                                    nullptr);
            vkCmdPushConstants(c.cmd, layout, VK_SHADER_STAGE_ALL, 0, sizeof(push), &push);
            vkCmdDraw(c.cmd, 3, 1, 0, 0);
            ++c.draws;
            vkCmdEndRendering(c.cmd);
        });
}

}  // namespace viper::render
