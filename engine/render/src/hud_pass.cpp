#include "hud_pass.hpp"

#include "shader_types.hpp"

#include <algorithm>

namespace viper::render {

namespace {

using gpu::HudPush;
using SegmentGpu = gpu::HudSegment;

}  // namespace

HudPass::HudPass(RenderContext& ctx) : ctx_(ctx) {
    Gpu& g = ctx_.gpu();
    const BindingDesc bindings[] = {
        {0, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, VK_SHADER_STAGE_VERTEX_BIT},
        {1, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, VK_SHADER_STAGE_FRAGMENT_BIT},
    };
    set_layout_ = create_set_layout(g, bindings);
    layout_ = ctx_.pipeline_layout(set_layout_);
    for (std::uint32_t i = 0; i < kFramesInFlight; ++i) {
        segments_[i] = g.create_buffer(sizeof(SegmentGpu) * kMaxSegments,
                                       VK_BUFFER_USAGE_STORAGE_BUFFER_BIT, true, "hud segments");
        sets_[i] = ctx_.allocate(set_layout_);
        if (segments_[i].buffer == VK_NULL_HANDLE || sets_[i] == VK_NULL_HANDLE) {
            return;
        }
        DescriptorWriter()
            .buffer(0, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, segments_[i])
            .write(ctx_.device(), sets_[i]);
    }
    ok_ = layout_ != VK_NULL_HANDLE;
}

HudPass::~HudPass() {
    const VkDevice d = ctx_.device();
    for (auto& [format, pipe] : pipes_) {
        destroy_pipeline(d, pipe);
    }
    destroy_layout(d, layout_);
    destroy_layout(d, set_layout_);
    for (Buffer& b : segments_) {
        ctx_.gpu().destroy(b);
    }
}

void HudPass::extract(const Scene& scene, std::span<const CullView> /*cull*/, std::uint32_t slot) {
    const std::span<const std::pair<float3, float3>> segments = scene.hud;
    slot %= kFramesInFlight;
    if (!ok_) {
        counts_[slot] = 0;
        return;
    }
    const auto n = static_cast<std::uint32_t>(std::min<std::size_t>(segments.size(), kMaxSegments));
    auto* out = static_cast<SegmentGpu*>(segments_[slot].mapped);
    for (std::uint32_t i = 0; i < n; ++i) {
        const auto& [a, b] = segments[i];
        out[i] = {{a.x, a.y, a.z, 0.0F}, {b.x, b.y, b.z, 0.0F}};
    }
    counts_[slot] = n;
}

void HudPass::set_source(const ViewTarget& target) {
    if (!ok_ || !target.valid()) {
        return;
    }
    for (const VkDescriptorSet set : sets_) {
        DescriptorWriter()
            .image(1, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, target.color.view,
                   VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL, ctx_.linear_clamp())
            .write(ctx_.device(), set);
    }
}

bool HudPass::create_output_pipelines(VkFormat output_format) {
    // One pipeline per output format, kept: a resize or a new swapchain of
    // the same format reuses it.
    for (const auto& [format, pipe] : pipes_) {
        if (format == output_format) {
            return pipe != VK_NULL_HANDLE;
        }
    }
    GraphicsPipelineDesc d;
    d.vertex = "hud.vert";
    d.fragment = "hud.frag";
    d.layout = layout_;
    d.cull = VK_CULL_MODE_NONE;
    d.depth_test = false;
    d.depth_write = false;
    d.blend = GraphicsPipelineDesc::Blend::Additive;
    d.color_formats = {output_format};
    const VkPipeline pipe = create_graphics_pipeline(ctx_.gpu(), d);
    pipes_.emplace_back(output_format, pipe);
    return pipe != VK_NULL_HANDLE;
}

void HudPass::add_output_passes(OutputContext& out) {
    add_pass(
        out.graph, out.frame_set, out.slot, out.source, out.layer, out.output, out.extent,
        std::max(0.8F, static_cast<float>(out.extent.height) / (out.headset ? 2160.0F : 1080.0F)));
}

void HudPass::add_pass(RenderGraph& graph, VkDescriptorSet frame_set, std::uint32_t slot,
                       ViewTarget& source, std::uint32_t view, Image& output,
                       VkExtent2D output_extent, float line_px) {
    slot %= kFramesInFlight;
    const std::uint32_t n = counts_[slot];
    VkPipeline pipe = VK_NULL_HANDLE;
    for (const auto& [format, p] : pipes_) {
        if (format == output.format) {
            pipe = p;
        }
    }
    if (n == 0 || pipe == VK_NULL_HANDLE) {
        return;
    }
    const HudPush push{
        static_cast<std::int32_t>(view),
        line_px,
        {static_cast<float>(output_extent.width), static_cast<float>(output_extent.height)}};
    graph.add_pass("hud", {{&source.color, Use::SampledGraphics}, {&output, Use::ColorWrite}},
                   [this, frame_set, slot, n, push, pipe, &output, output_extent](PassContext& c) {
                       VkRenderingAttachmentInfo color{};
                       color.sType = VK_STRUCTURE_TYPE_RENDERING_ATTACHMENT_INFO;
                       color.imageView = output.view;
                       color.imageLayout = VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL;
                       color.loadOp = VK_ATTACHMENT_LOAD_OP_LOAD;
                       color.storeOp = VK_ATTACHMENT_STORE_OP_STORE;
                       VkRenderingInfo ri{};
                       ri.sType = VK_STRUCTURE_TYPE_RENDERING_INFO;
                       ri.renderArea = {{0, 0}, output_extent};
                       ri.layerCount = 1;
                       ri.colorAttachmentCount = 1;
                       ri.pColorAttachments = &color;
                       vkCmdBeginRendering(c.cmd, &ri);
                       const VkViewport vp{0.0F, 0.0F, push.size.x, push.size.y, 0.0F, 1.0F};
                       const VkRect2D sc{{0, 0}, output_extent};
                       vkCmdSetViewport(c.cmd, 0, 1, &vp);
                       vkCmdSetScissor(c.cmd, 0, 1, &sc);
                       const VkDescriptorSet sets[] = {frame_set, sets_[slot]};
                       vkCmdBindPipeline(c.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, pipe);
                       vkCmdBindDescriptorSets(c.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, layout_, 0,
                                               2, sets, 0, nullptr);
                       vkCmdPushConstants(c.cmd, layout_, VK_SHADER_STAGE_ALL, 0, sizeof(push),
                                          &push);
                       vkCmdDraw(c.cmd, 6, n, 0, 0);
                       ++c.draws;
                       c.triangles += 2ULL * n;
                       vkCmdEndRendering(c.cmd);
                   });
}

}  // namespace viper::render
