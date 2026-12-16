#include "terrain_pass.hpp"

#include <viper/core/log.hpp>

#include <algorithm>
#include <array>

namespace viper::render {

TerrainPass::TerrainPass(RenderContext& ctx, const TerrainOptions& options) : ctx_(ctx) {
    Gpu& g = ctx_.gpu();
    terrain_ = std::make_unique<TerrainRenderer>(g, options);
    if (!terrain_->ok()) {
        return;
    }
    for (Buffer& b : staging_) {
        b = g.create_buffer(kStagingBytes, VK_BUFFER_USAGE_TRANSFER_SRC_BIT, true,
                            "terrain staging");
        if (b.buffer == VK_NULL_HANDLE) {
            return;
        }
    }

    VkSamplerCreateInfo sci{};
    sci.sType = VK_STRUCTURE_TYPE_SAMPLER_CREATE_INFO;
    sci.magFilter = VK_FILTER_LINEAR;
    sci.minFilter = VK_FILTER_LINEAR;
    sci.mipmapMode = VK_SAMPLER_MIPMAP_MODE_LINEAR;
    sci.addressModeU = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
    sci.addressModeV = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
    sci.addressModeW = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
    sci.maxLod = VK_LOD_CLAMP_NONE;
    if (g.anisotropy()) {
        sci.anisotropyEnable = VK_TRUE;
        sci.maxAnisotropy = std::min(8.0F, g.limits().maxSamplerAnisotropy);
    }
    if (!vk_ok(vkCreateSampler(ctx_.device(), &sci, nullptr, &sampler_),
               "vkCreateSampler (terrain)")) {
        return;
    }

    const BindingDesc bindings[] = {
        {0, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, VK_SHADER_STAGE_FRAGMENT_BIT},
        {1, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, VK_SHADER_STAGE_FRAGMENT_BIT},
        {2, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, VK_SHADER_STAGE_FRAGMENT_BIT},
        {3, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, VK_SHADER_STAGE_FRAGMENT_BIT},
    };
    set_layout_ = create_set_layout(g, bindings);
    layout_ = ctx_.pipeline_layout(set_layout_);
    set_ = ctx_.allocate(set_layout_);
    if (set_ == VK_NULL_HANDLE || layout_ == VK_NULL_HANDLE) {
        return;
    }
    DescriptorWriter()
        .image(0, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, terrain_->albedo().view,
               VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL, sampler_)
        .image(1, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, terrain_->relief().view,
               VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL, sampler_)
        .image(2, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, terrain_->shadow_heights().view,
               VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL, sampler_)
        .image(3, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, terrain_->sun_visibility().view,
               VK_IMAGE_LAYOUT_GENERAL, ctx_.linear_clamp())
        .write(ctx_.device(), set_);

    if (terrain_->sharp()) {
        const BindingDesc sb[] = {
            {0, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, VK_SHADER_STAGE_COMPUTE_BIT},
            {1, VK_DESCRIPTOR_TYPE_STORAGE_IMAGE, VK_SHADER_STAGE_COMPUTE_BIT},
        };
        shadow_set_layout_ = create_set_layout(g, sb);
        shadow_layout_ = ctx_.pipeline_layout(shadow_set_layout_);
        shadow_set_ = ctx_.allocate(shadow_set_layout_);
        if (shadow_set_ == VK_NULL_HANDLE || shadow_layout_ == VK_NULL_HANDLE) {
            return;
        }
        DescriptorWriter()
            .image(0, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, terrain_->shadow_heights().view,
                   VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL, ctx_.linear_clamp())
            .image(1, VK_DESCRIPTOR_TYPE_STORAGE_IMAGE, terrain_->sun_visibility().view,
                   VK_IMAGE_LAYOUT_GENERAL)
            .write(ctx_.device(), shadow_set_);
        shadow_pipe_ = create_compute_pipeline(g, "terrain_shadow.comp", shadow_layout_);
        if (shadow_pipe_ == VK_NULL_HANDLE) {
            return;
        }
    }
    ok_ = true;
}

TerrainPass::~TerrainPass() {
    const VkDevice d = ctx_.device();
    terrain_.reset();
    destroy_pipeline(d, pipe_);
    destroy_layout(d, layout_);
    destroy_layout(d, set_layout_);
    destroy_pipeline(d, shadow_pipe_);
    destroy_layout(d, shadow_layout_);
    destroy_layout(d, shadow_set_layout_);
    if (sampler_ != VK_NULL_HANDLE) {
        vkDestroySampler(d, sampler_, nullptr);
    }
    for (Buffer& b : staging_) {
        ctx_.gpu().destroy(b);
    }
}

void TerrainPass::add_upload_pass(RenderGraph& graph, std::uint32_t slot) {
    graph.add_pass("terrain upload", {}, [this, slot](PassContext& c) {
        VkDeviceSize offset = 0;
        terrain_->upload(c.cmd, staging_[slot % kFramesInFlight], offset);
    });
}

void TerrainPass::add_shadow_pass(RenderGraph& graph, VkDescriptorSet frame_set) {
    if (shadow_pipe_ == VK_NULL_HANDLE || terrain_->shadow_jobs().empty()) {
        return;
    }
    graph.add_pass("terrain shadows", {}, [this, frame_set](PassContext& c) {
        // Earlier frames' terrain draws read the slots rewritten here.
        memory_barrier(c.cmd, VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT, VK_ACCESS_2_NONE,
                       VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
                       VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT);
        const VkDescriptorSet sets[] = {frame_set, shadow_set_};
        vkCmdBindPipeline(c.cmd, VK_PIPELINE_BIND_POINT_COMPUTE, shadow_pipe_);
        vkCmdBindDescriptorSets(c.cmd, VK_PIPELINE_BIND_POINT_COMPUTE, shadow_layout_, 0, 2, sets,
                                0, nullptr);
        const auto& sun = terrain_->sun_step();
        constexpr std::uint32_t kGroups = TerrainRenderer::kSunVisSize / 8;
        for (const TerrainRenderer::ShadowJob& j : terrain_->shadow_jobs()) {
            const std::array<float4, 2> push{
                j.rect, float4{sun[0], sun[1], sun[2], static_cast<float>(j.slot)}};
            vkCmdPushConstants(c.cmd, shadow_layout_, VK_SHADER_STAGE_ALL, 0, sizeof(push),
                               push.data());
            vkCmdDispatch(c.cmd, kGroups, kGroups, 1);
            c.dispatch_groups += std::uint64_t{kGroups} * kGroups;
        }
        memory_barrier(
            c.cmd, VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT, VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT,
            VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT, VK_ACCESS_2_SHADER_SAMPLED_READ_BIT);
    });
}

void TerrainPass::create_pipelines(const TargetFormat& format) {
    destroy_pipeline(ctx_.device(), pipe_);
    GraphicsPipelineDesc d;
    d.vertex = "terrain.vert";
    d.fragment = "terrain.frag";
    d.layout = layout_;
    d.cull = VK_CULL_MODE_NONE;
    d.color_formats = {format.color};
    d.depth_format = format.depth;
    d.view_mask = format.view_mask();
    d.samples = format.samples;
    d.bindings = {{0, sizeof(TerrainRenderer::Vertex), VK_VERTEX_INPUT_RATE_VERTEX}};
    d.attributes = {{0, 0, VK_FORMAT_R32G32B32_SFLOAT, 0},
                    {1, 0, VK_FORMAT_R8G8B8A8_SNORM, 12},
                    {2, 0, VK_FORMAT_R16G16_UNORM, 16}};
    pipe_ = create_graphics_pipeline(ctx_.gpu(), d);
}

void TerrainPass::draw(PassContext& ctx, VkDescriptorSet frame_set,
                       const sim::Vec3& ref_eye) const {
    if (pipe_ == VK_NULL_HANDLE) {
        return;
    }
    const VkDescriptorSet sets[] = {frame_set, set_};
    vkCmdBindPipeline(ctx.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, pipe_);
    vkCmdBindDescriptorSets(ctx.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, layout_, 0, 2, sets, 0,
                            nullptr);
    terrain_->draw(ctx, layout_, ref_eye);
}

}  // namespace viper::render
