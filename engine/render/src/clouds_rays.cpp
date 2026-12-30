#include "clouds_rays.hpp"

#include <viper/core/log.hpp>

#include <algorithm>
#include <cstring>
#include <shared.h>
#include <span>

namespace viper::render {

namespace {

constexpr VkDeviceSize kRaysBytes =
    VkDeviceSize{8} * VIPER_RAYS_IMAGES * VIPER_RAYS_WIDE * VIPER_RAYS_WIDE;
constexpr VkDeviceSize kTotalsBytes = VkDeviceSize{4} * VIPER_RAYS_MARCHES * VIPER_RAYS_TOTALS;

}  // namespace

void CloudsRays::Pipes::destroy(Gpu& gpu) {
    for (VkPipeline* p : all()) {
        gpu.destroy_later(*p);
    }
}

CloudsRays::CloudsRays(RenderContext& ctx, VkDescriptorSetLayout march, VkDescriptorSetLayout far,
                       VkDescriptorSetLayout picture)
    : ctx_(ctx) {
    Gpu& g = ctx_.gpu();
    if (!g.fragment_counts()) {
        VIPER_LOG_ERROR("render", "clouds: this GPU cannot count what its rays do");
        return;
    }
    constexpr VkBufferUsageFlags kStorage = VK_BUFFER_USAGE_STORAGE_BUFFER_BIT;
    rays_ = g.create_buffer(kRaysBytes, kStorage, false, "clouds rays");
    totals_ = g.create_buffer(
        kTotalsBytes,
        kStorage | VK_BUFFER_USAGE_TRANSFER_SRC_BIT | VK_BUFFER_USAGE_TRANSFER_DST_BIT, false,
        "clouds ray totals");
    bool made = rays_.buffer != VK_NULL_HANDLE && totals_.buffer != VK_NULL_HANDLE;
    for (Buffer& b : readback_) {
        b = g.create_buffer(kTotalsBytes, VK_BUFFER_USAGE_TRANSFER_DST_BIT, true,
                            "clouds ray totals out");
        made = made && b.mapped != nullptr;
    }
    constexpr VkDescriptorType kBuffer = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
    constexpr VkShaderStageFlags kStages =
        VK_SHADER_STAGE_FRAGMENT_BIT | VK_SHADER_STAGE_COMPUTE_BIT;
    const BindingDesc bindings[] = {{0, kBuffer, kStages}, {1, kBuffer, kStages}};
    set_layout_ = create_set_layout(g, bindings);
    if (!made || set_layout_ == VK_NULL_HANDLE) {
        return;
    }
    const VkDescriptorSetLayout for_march[] = {ctx_.frame_layout(), march, set_layout_};
    const VkDescriptorSetLayout for_picture[] = {ctx_.frame_layout(), picture, set_layout_};
    const VkDescriptorSetLayout for_far[] = {ctx_.frame_layout(), march, far, set_layout_};
    march_layout_ = create_pipeline_layout(g, for_march, kPushBytes);
    far_layout_ = create_pipeline_layout(g, for_far, kPushBytes);
    picture_layout_ = create_pipeline_layout(g, for_picture, kPushBytes);
    set_ = ctx_.allocate(set_layout_);
    ok_ = march_layout_ != VK_NULL_HANDLE && far_layout_ != VK_NULL_HANDLE &&
          picture_layout_ != VK_NULL_HANDLE && set_ != VK_NULL_HANDLE;
    if (ok_) {
        DescriptorWriter()
            .buffer(0, kBuffer, rays_)
            .buffer(1, kBuffer, totals_)
            .write(ctx_.device(), set_);
    }
}

CloudsRays::~CloudsRays() {
    Gpu& g = ctx_.gpu();
    pipes_.destroy_all(g);
    g.destroy_later(rays_);
    g.destroy_later(totals_);
    for (Buffer& b : readback_) {
        g.destroy_later(b);
    }
    ctx_.free_later(set_);
    destroy_layout(ctx_.device(), march_layout_);
    destroy_layout(ctx_.device(), far_layout_);
    destroy_layout(ctx_.device(), picture_layout_);
    destroy_layout(ctx_.device(), set_layout_);
}

const CloudsRays::Pipes* CloudsRays::pipes(const TargetFormat& format, VkFormat image,
                                           VkFormat distance) {
    if (!ok_) {
        return nullptr;
    }
    if (!pipes_.contains(format)) {
        const bool headset = format.views > 1;
        Pipes p;
        GraphicsPipelineDesc d;
        d.vertex = "clouds_march.vert";
        d.layout = march_layout_;
        d.cull = VK_CULL_MODE_NONE;
        d.depth_test = false;
        d.depth_write = false;
        d.color_formats = {image, distance};
        d.view_mask = format.view_mask();
        d.fragment = headset ? "clouds_near.frag+SHARED+CLOUD_SHAPES+CLOUD_BOXES+RAYS"
                             : "clouds_near.frag+CLOUD_SHAPES+CLOUD_BOXES+RAYS";
        p.near = create_graphics_pipeline(ctx_.gpu(), d);
        if (headset) {
            d.view_mask = 1;
            d.fragment = "clouds_shared.frag+CLOUD_SHAPES+CLOUD_BOXES+RAYS";
            p.shared = create_graphics_pipeline(ctx_.gpu(), d);
        }
        p.far =
            create_compute_pipeline(ctx_.gpu(),
                                    headset ? "clouds_far.comp+SHARED+CLOUD_SHAPES+CLOUD_BOXES+RAYS"
                                            : "clouds_far.comp+CLOUD_SHAPES+CLOUD_BOXES+RAYS",
                                    far_layout_);
        d.vertex = "fullscreen.vert";
        d.layout = picture_layout_;
        d.view_mask = format.view_mask();
        d.color_formats = {format.color};
        d.samples = format.samples;
        d.write_masks = {VK_COLOR_COMPONENT_R_BIT | VK_COLOR_COMPONENT_G_BIT |
                         VK_COLOR_COMPONENT_B_BIT};
        d.fragment = headset ? "clouds_rays.frag+SHARED" : "clouds_rays.frag";
        p.picture = create_graphics_pipeline(ctx_.gpu(), d);
        d.fragment = headset ? "clouds_rays.frag+SHARED+WAITING" : "clouds_rays.frag+WAITING";
        p.waiting = create_graphics_pipeline(ctx_.gpu(), d);
        pipes_.add(format, p);
    }
    const Pipes* p = pipes_.find(format);
    const bool built = p->near != VK_NULL_HANDLE && p->far != VK_NULL_HANDLE &&
                       p->picture != VK_NULL_HANDLE && p->waiting != VK_NULL_HANDLE &&
                       (p->shared != VK_NULL_HANDLE || format.views == 1);
    return built ? p : nullptr;
}

void CloudsRays::retain_pipelines(std::span<const TargetFormat> used) {
    pipes_.retain(ctx_.gpu(), used);
}

void CloudsRays::add_clear_pass(RenderGraph& graph, std::uint32_t slot) {
    if (pending_[slot]) {
        pending_[slot] = false;
        std::array<std::uint32_t, kTotalsBytes / 4> totals{};
        std::memcpy(totals.data(), readback_[slot].mapped, kTotalsBytes);
        counts_ = clouds::ray_counts(totals);
    }
    graph.add_pass(
        "clouds rays clear", {}, {{&totals_, BufferUse::TransferDst}},
        [this](PassContext& c) { vkCmdFillBuffer(c.cmd, totals_.buffer, 0, VK_WHOLE_SIZE, 0); });
}

void CloudsRays::add_count_pass(RenderGraph& graph, std::uint32_t slot) {
    graph.add_pass("clouds rays count", {},
                   {{&totals_, BufferUse::TransferSrc}, {&readback_[slot], BufferUse::TransferDst}},
                   [this, slot](PassContext& c) {
                       const VkBufferCopy all{0, 0, kTotalsBytes};
                       vkCmdCopyBuffer(c.cmd, totals_.buffer, readback_[slot].buffer, 1, &all);
                   });
    graph.add_pass("clouds rays out", {}, {{&readback_[slot], BufferUse::HostRead}}, {});
    pending_[slot] = true;
}

}  // namespace viper::render
