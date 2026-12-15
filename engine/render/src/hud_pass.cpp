#include "hud_pass.hpp"

#include <algorithm>

namespace viper::render {

namespace {

// Mirrors Segment in shaders/hud.vert (std430).
struct SegmentGpu {
    float4 a;
    float4 b;
};

}  // namespace

HudPass::HudPass(RenderContext& ctx) : ctx_(ctx) {
    Gpu& g = ctx_.gpu();
    const BindingDesc bindings[] = {
        {0, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, VK_SHADER_STAGE_VERTEX_BIT},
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
    destroy_pipeline(d, pipe_);
    destroy_layout(d, layout_);
    destroy_layout(d, set_layout_);
    for (Buffer& b : segments_) {
        ctx_.gpu().destroy(b);
    }
}

void HudPass::update(std::uint32_t slot, std::span<const std::pair<float3, float3>> segments) {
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

void HudPass::create_pipelines(const TargetFormat& format) {
    destroy_pipeline(ctx_.device(), pipe_);
    GraphicsPipelineDesc d;
    d.vertex = "hud.vert";
    d.fragment = "hud.frag";
    d.layout = layout_;
    d.cull = VK_CULL_MODE_NONE;
    d.depth_test = false;
    d.depth_write = false;
    d.blend = GraphicsPipelineDesc::Blend::Additive;
    d.color_formats = {format.color};
    d.depth_format = format.depth;
    d.view_mask = format.view_mask();
    d.samples = format.samples;
    pipe_ = create_graphics_pipeline(ctx_.gpu(), d);
}

void HudPass::draw(PassContext& ctx, VkDescriptorSet frame_set, std::uint32_t slot) const {
    slot %= kFramesInFlight;
    const std::uint32_t n = counts_[slot];
    if (n == 0 || pipe_ == VK_NULL_HANDLE) {
        return;
    }
    const VkDescriptorSet sets[] = {frame_set, sets_[slot]};
    vkCmdBindPipeline(ctx.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, pipe_);
    vkCmdBindDescriptorSets(ctx.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, layout_, 0, 2, sets, 0,
                            nullptr);
    vkCmdDraw(ctx.cmd, 6, n, 0, 0);
    ++ctx.draws;
    ctx.triangles += 2ULL * n;
}

}  // namespace viper::render
