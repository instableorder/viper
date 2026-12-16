#include "tonemap_pass.hpp"

#include "shader_types.hpp"

#include <utility>
#include <vector>

namespace viper::render {

TonemapPass::TonemapPass(RenderContext& ctx) : ctx_(ctx) {
    const BindingDesc bindings[] = {
        {0, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, VK_SHADER_STAGE_FRAGMENT_BIT},
        {1, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, VK_SHADER_STAGE_FRAGMENT_BIT},
        {2, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, VK_SHADER_STAGE_FRAGMENT_BIT},
    };
    set_layout_ = create_set_layout(ctx_.gpu(), bindings);
    layout_ = ctx_.pipeline_layout(set_layout_);
    set_ = ctx_.allocate(set_layout_);
    // Depth and velocity are read texel by texel (debug views).
    VkSamplerCreateInfo sci{};
    sci.sType = VK_STRUCTURE_TYPE_SAMPLER_CREATE_INFO;
    sci.magFilter = VK_FILTER_NEAREST;
    sci.minFilter = VK_FILTER_NEAREST;
    sci.addressModeU = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
    sci.addressModeV = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
    sci.addressModeW = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
    ok_ = set_ != VK_NULL_HANDLE && layout_ != VK_NULL_HANDLE &&
          vk_ok(vkCreateSampler(ctx_.device(), &sci, nullptr, &nearest_), "vkCreateSampler");
}

TonemapPass::~TonemapPass() {
    const VkDevice d = ctx_.device();
    for (auto& p : pipes_) {
        destroy_pipeline(d, p.picture);
        destroy_pipeline(d, p.debug);
    }
    destroy_layout(d, layout_);
    destroy_layout(d, set_layout_);
    if (nearest_ != VK_NULL_HANDLE) {
        vkDestroySampler(d, nearest_, nullptr);
    }
}

void TonemapPass::set_source(const ViewTarget& target) {
    if (!ok_ || !target.valid()) {
        return;
    }
    // Without a velocity target, binding 2 holds the colour (the velocity
    // view is then never drawn).
    const VkImageView velocity =
        target.velocity.view != VK_NULL_HANDLE ? target.velocity.view : target.color.view;
    DescriptorWriter()
        .image(0, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, target.color.view,
               VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL, ctx_.linear_clamp())
        .image(1, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, target.resolved_depth().view,
               VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL, nearest_)
        .image(2, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, velocity,
               VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL, nearest_)
        .write(ctx_.device(), set_);
}

bool TonemapPass::create_pipelines(VkFormat output_format) {
    // One pipeline per output format, kept: a resize or a new swapchain of
    // the same format reuses it.
    for (const auto& p : pipes_) {
        if (p.format == output_format) {
            return p.picture != VK_NULL_HANDLE && p.debug != VK_NULL_HANDLE;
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
    Pipes p{output_format, create_graphics_pipeline(ctx_.gpu(), d), VK_NULL_HANDLE};
    // The debug views read depth and velocity; the picture shader does not,
    // so the normal frame never declares (or waits on) those images.
    d.fragment = "tonemap_debug.frag";
    p.debug = create_graphics_pipeline(ctx_.gpu(), d);
    pipes_.push_back(p);
    return p.picture != VK_NULL_HANDLE && p.debug != VK_NULL_HANDLE;
}

void TonemapPass::add_pass(RenderGraph& graph, VkDescriptorSet frame_set, ViewTarget& source,
                           std::uint32_t layer, Image& output, VkExtent2D output_extent,
                           const DebugView& debug) {
    const int view =
        debug.view == VIPER_VIEW_VELOCITY && !source.format.has_velocity() ? 0 : debug.view;
    const bool debugging = view != VIPER_VIEW_FINAL;
    VkPipeline pipe = VK_NULL_HANDLE;
    for (const auto& p : pipes_) {
        if (p.format == output.format) {
            pipe = debugging ? p.debug : p.picture;
        }
    }
    std::vector<ImageUse> uses{{&source.color, Use::SampledGraphics}, {&output, Use::ColorWrite}};
    if (debugging) {
        // The debug shader reads every binding it has.
        uses.push_back({&source.resolved_depth(), Use::SampledGraphics});
        if (source.format.has_velocity()) {
            uses.push_back({&source.velocity, Use::SampledGraphics});
        }
    }
    const gpu::TonemapPush push{static_cast<std::int32_t>(layer), view,
                                static_cast<float>(debug.near_plane), 0.0F};
    graph.add_pass("tonemap", std::move(uses),
                   [this, frame_set, push, pipe, &output, output_extent](PassContext& c) {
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
                       vkCmdPushConstants(c.cmd, layout_, VK_SHADER_STAGE_ALL, 0, sizeof(push),
                                          &push);
                       vkCmdDraw(c.cmd, 3, 1, 0, 0);
                       ++c.draws;
                       vkCmdEndRendering(c.cmd);
                   });
}

}  // namespace viper::render
