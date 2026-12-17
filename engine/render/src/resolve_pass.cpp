#include "resolve_pass.hpp"

#include "shader_types.hpp"

#include <array>
#include <utility>
#include <vector>

namespace viper::render {

ResolvePass::ResolvePass(RenderContext& ctx) : ctx_(ctx) {
    const BindingDesc bindings[] = {
        {0, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, VK_SHADER_STAGE_FRAGMENT_BIT},
        {1, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, VK_SHADER_STAGE_FRAGMENT_BIT},
    };
    set_layout_ = create_set_layout(ctx_.gpu(), bindings);
    layout_ = ctx_.pipeline_layout(set_layout_);
    ok_ = set_layout_ != VK_NULL_HANDLE && layout_ != VK_NULL_HANDLE;
}

ResolvePass::~ResolvePass() {
    const VkDevice d = ctx_.device();
    pipes_.destroy_all(ctx_.gpu());
    destroy_layout(d, layout_);
    destroy_layout(d, set_layout_);
}

VkDescriptorSet ResolvePass::create_source(const ViewTarget& target) {
    if (!ok_ || !target.multisampled() || target.msaa.view == VK_NULL_HANDLE) {
        return VK_NULL_HANDLE;
    }
    const VkDescriptorSet set = ctx_.allocate(set_layout_);
    if (set == VK_NULL_HANDLE) {
        return set;
    }
    // Without a velocity target, binding 1 holds the colour (never read).
    const VkImageView velocity =
        target.velocity_msaa.view != VK_NULL_HANDLE ? target.velocity_msaa.view : target.msaa.view;
    DescriptorWriter()
        .image(0, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, target.msaa.view,
               VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL, ctx_.linear_clamp())
        .image(1, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, velocity,
               VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL, ctx_.linear_clamp())
        .write(ctx_.device(), set);
    return set;
}

bool ResolvePass::create_pipelines(const TargetFormat& format) {
    if (format.samples == VK_SAMPLE_COUNT_1_BIT || pipes_.contains(format)) {
        return true;  // not needed, or made before
    }
    GraphicsPipelineDesc d;
    d.vertex = "fullscreen.vert";
    d.fragment = format.has_velocity() ? "resolve_velocity.frag" : "resolve.frag";
    d.layout = layout_;
    d.cull = VK_CULL_MODE_NONE;
    d.depth_test = false;
    d.depth_write = false;
    d.color_formats = format.color_formats();
    d.view_mask = format.view_mask();
    const Pipes p{create_graphics_pipeline(ctx_.gpu(), d)};
    pipes_.add(format, p);
    return p.resolve != VK_NULL_HANDLE;
}

void ResolvePass::retain_pipelines(std::span<const TargetFormat> used) {
    pipes_.retain(ctx_.gpu(), used);
}

void ResolvePass::add_pass(RenderGraph& graph, VkDescriptorSet frame_set, VkDescriptorSet source,
                           ViewTarget& target) {
    const Pipes* p = pipes_.find(target.format);
    const VkPipeline pipe = p != nullptr ? p->resolve : VK_NULL_HANDLE;
    std::vector<ImageUse> uses{{&target.msaa, Use::SampledGraphics},
                               {&target.color, Use::ColorWrite}};
    if (target.format.has_velocity()) {
        uses.push_back({&target.velocity_msaa, Use::SampledGraphics});
        uses.push_back({&target.velocity, Use::ColorWrite});
    }
    graph.add_pass(
        "resolve", std::move(uses), [this, frame_set, source, pipe, &target](PassContext& c) {
            if (pipe == VK_NULL_HANDLE || source == VK_NULL_HANDLE) {
                return;
            }
            VkRenderingAttachmentInfo color{};
            color.sType = VK_STRUCTURE_TYPE_RENDERING_ATTACHMENT_INFO;
            color.imageView = target.color.view;
            color.imageLayout = VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL;
            color.loadOp = VK_ATTACHMENT_LOAD_OP_DONT_CARE;
            color.storeOp = VK_ATTACHMENT_STORE_OP_STORE;
            std::array<VkRenderingAttachmentInfo, 2> colors{color, color};
            colors[1].imageView = target.velocity.view;
            VkRenderingInfo ri{};
            ri.sType = VK_STRUCTURE_TYPE_RENDERING_INFO;
            ri.renderArea = {{0, 0}, target.extent};
            ri.layerCount = 1;
            ri.viewMask = target.format.view_mask();
            ri.colorAttachmentCount = target.format.has_velocity() ? 2 : 1;
            ri.pColorAttachments = colors.data();
            vkCmdBeginRendering(c.cmd, &ri);
            const VkViewport vp{0.0F,
                                0.0F,
                                static_cast<float>(target.extent.width),
                                static_cast<float>(target.extent.height),
                                0.0F,
                                1.0F};
            const VkRect2D sc{{0, 0}, target.extent};
            vkCmdSetViewport(c.cmd, 0, 1, &vp);
            vkCmdSetScissor(c.cmd, 0, 1, &sc);
            const VkDescriptorSet sets[] = {frame_set, source};
            vkCmdBindPipeline(c.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, pipe);
            vkCmdBindDescriptorSets(c.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, layout_, 0, 2, sets, 0,
                                    nullptr);
            const gpu::ResolvePush push{static_cast<std::int32_t>(target.format.samples)};
            vkCmdPushConstants(c.cmd, layout_, VK_SHADER_STAGE_ALL, 0, sizeof(push), &push);
            vkCmdDraw(c.cmd, 3, 1, 0, 0);
            ++c.draws;
            vkCmdEndRendering(c.cmd);
        });
}

}  // namespace viper::render
