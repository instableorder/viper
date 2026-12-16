#include "tonemap_pass.hpp"

#include "shader_types.hpp"

namespace viper::render {

TonemapPass::TonemapPass(RenderContext& ctx) : ctx_(ctx) {
    const BindingDesc bindings[] = {
        {0, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, VK_SHADER_STAGE_FRAGMENT_BIT},
    };
    set_layout_ = create_set_layout(ctx_.gpu(), bindings);
    layout_ = ctx_.pipeline_layout(set_layout_);
    set_ = ctx_.allocate(set_layout_);
    ok_ = set_ != VK_NULL_HANDLE && layout_ != VK_NULL_HANDLE;
}

TonemapPass::~TonemapPass() {
    const VkDevice d = ctx_.device();
    for (auto& [format, pipe] : pipes_) {
        destroy_pipeline(d, pipe);
    }
    destroy_layout(d, layout_);
    destroy_layout(d, set_layout_);
}

void TonemapPass::set_source(const ViewTarget& target) {
    if (!ok_ || !target.valid()) {
        return;
    }
    DescriptorWriter()
        .image(0, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, target.color.view,
               VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL, ctx_.linear_clamp())
        .write(ctx_.device(), set_);
}

bool TonemapPass::create_pipelines(VkFormat output_format) {
    // One pipeline per output format, kept: a resize or a new swapchain of
    // the same format reuses it.
    for (const auto& [format, pipe] : pipes_) {
        if (format == output_format) {
            return pipe != VK_NULL_HANDLE;
        }
    }
    GraphicsPipelineDesc d;
    d.vertex = "fullscreen.vert";
    d.fragment = "tonemap.frag";
    d.layout = layout_;
    d.cull = VK_CULL_MODE_NONE;
    d.depth_test = false;
    d.depth_write = false;
    d.color_formats = {output_format};
    const VkPipeline pipe = create_graphics_pipeline(ctx_.gpu(), d);
    pipes_.emplace_back(output_format, pipe);
    return pipe != VK_NULL_HANDLE;
}

void TonemapPass::add_pass(RenderGraph& graph, VkDescriptorSet frame_set, ViewTarget& source,
                           std::uint32_t layer, Image& output, VkExtent2D output_extent) {
    VkPipeline pipe = VK_NULL_HANDLE;
    for (const auto& [format, p] : pipes_) {
        if (format == output.format) {
            pipe = p;
        }
    }
    graph.add_pass("tonemap", {{&source.color, Use::SampledGraphics}, {&output, Use::ColorWrite}},
                   [this, frame_set, layer, pipe, &output, output_extent](PassContext& c) {
                       if (pipe == VK_NULL_HANDLE) {
                           return;
                       }
                       VkRenderingAttachmentInfo color{};
                       color.sType = VK_STRUCTURE_TYPE_RENDERING_ATTACHMENT_INFO;
                       color.imageView = output.view;
                       color.imageLayout = VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL;
                       color.loadOp = VK_ATTACHMENT_LOAD_OP_DONT_CARE;
                       color.storeOp = VK_ATTACHMENT_STORE_OP_STORE;
                       VkRenderingInfo ri{};
                       ri.sType = VK_STRUCTURE_TYPE_RENDERING_INFO;
                       ri.renderArea = {{0, 0}, output_extent};
                       ri.layerCount = 1;
                       ri.colorAttachmentCount = 1;
                       ri.pColorAttachments = &color;
                       vkCmdBeginRendering(c.cmd, &ri);
                       const VkViewport vp{0.0F,
                                           0.0F,
                                           static_cast<float>(output_extent.width),
                                           static_cast<float>(output_extent.height),
                                           0.0F,
                                           1.0F};
                       const VkRect2D sc{{0, 0}, output_extent};
                       vkCmdSetViewport(c.cmd, 0, 1, &vp);
                       vkCmdSetScissor(c.cmd, 0, 1, &sc);
                       const VkDescriptorSet sets[] = {frame_set, set_};
                       vkCmdBindPipeline(c.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, pipe);
                       vkCmdBindDescriptorSets(c.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, layout_, 0,
                                               2, sets, 0, nullptr);
                       const gpu::TonemapPush push{static_cast<std::int32_t>(layer)};
                       vkCmdPushConstants(c.cmd, layout_, VK_SHADER_STAGE_ALL, 0, sizeof(push),
                                          &push);
                       vkCmdDraw(c.cmd, 3, 1, 0, 0);
                       ++c.draws;
                       vkCmdEndRendering(c.cmd);
                   });
}

}  // namespace viper::render
