#include "terrain_pass.hpp"

#include "material_table.hpp"

#include <viper/core/log.hpp>

#include <algorithm>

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
    };
    set_layout_ = create_set_layout(g, bindings);
    layout_ = ctx_.pipeline_layout(set_layout_, true);
    set_ = ctx_.allocate(set_layout_);
    if (set_ == VK_NULL_HANDLE || layout_ == VK_NULL_HANDLE) {
        return;
    }
    gpu::Material ground{};
    ground.base_color = {kGroundAlbedo[0], kGroundAlbedo[1], kGroundAlbedo[2], 0.0F};
    ground.albedo = -1;
    ground.normal = -1;
    backdrop_material_ = ctx_.materials().add_material(ground);
    if (backdrop_material_ == MaterialTable::kNone) {
        return;
    }
    DescriptorWriter()
        .image(0, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, terrain_->albedo().view,
               VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL, sampler_)
        .write(ctx_.device(), set_);
    ok_ = true;
}

TerrainPass::~TerrainPass() {
    const VkDevice d = ctx_.device();
    ctx_.materials().remove_material(backdrop_material_);
    terrain_.reset();
    destroy_pipeline(d, pipe_);
    destroy_pipeline(d, backdrop_pipe_);
    destroy_layout(d, layout_);
    destroy_layout(d, set_layout_);
    if (sampler_ != VK_NULL_HANDLE) {
        vkDestroySampler(d, sampler_, nullptr);
    }
    for (Buffer& b : staging_) {
        ctx_.gpu().destroy(b);
    }
}

void TerrainPass::add_upload_pass(RenderGraph& graph, std::uint32_t slot) {
    Buffer& staging = staging_[slot % kFramesInFlight];
    if (!terrain_->prepare_upload(staging)) {
        return;  // nothing new: no pass, no barriers
    }
    graph.add_pass("terrain upload", {},
                   {{&staging, BufferUse::TransferSrc},
                    {&terrain_->vertex_buffer(), BufferUse::TransferDst}},
                   [this](PassContext& c) { terrain_->record_upload(c.cmd); });
}

bool TerrainPass::create_pipelines(const TargetFormat& format) {
    ctx_.gpu().destroy_later(pipe_);
    ctx_.gpu().destroy_later(backdrop_pipe_);
    GraphicsPipelineDesc d;
    d.vertex = "terrain.vert";
    d.fragment = "terrain.frag";
    d.layout = layout_;
    d.cull = VK_CULL_MODE_NONE;
    d.color_formats = format.color_formats();
    d.write_masks = format.write_masks(false);  // the static world: no velocity
    d.depth_format = format.depth;
    d.view_mask = format.view_mask();
    d.samples = format.samples;
    d.bindings = {{0, sizeof(TerrainRenderer::Vertex), VK_VERTEX_INPUT_RATE_VERTEX}};
    d.attributes = {{0, 0, VK_FORMAT_R32G32B32_SFLOAT, 0},
                    {1, 0, VK_FORMAT_R8G8B8A8_SNORM, 12},
                    {2, 0, VK_FORMAT_R16G16_UNORM, 16}};
    pipe_ = create_graphics_pipeline(ctx_.gpu(), d);
    d.fragment = "backdrop.frag";
    backdrop_pipe_ = create_graphics_pipeline(ctx_.gpu(), d);
    return pipe_ != VK_NULL_HANDLE && backdrop_pipe_ != VK_NULL_HANDLE;
}

void TerrainPass::draw(PassContext& ctx, VkDescriptorSet frame_set,
                       const sim::Vec3& ref_eye) const {
    if (pipe_ == VK_NULL_HANDLE) {
        return;
    }
    const VkDescriptorSet sets[] = {frame_set, set_, ctx_.materials().set()};
    vkCmdBindPipeline(ctx.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, pipe_);
    vkCmdBindDescriptorSets(ctx.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, layout_, 0, 3, sets, 0,
                            nullptr);
    terrain_->draw(ctx, layout_, ref_eye);
    // Near to far: the backdrop after the nodes it surrounds.
    if (backdrop_pipe_ != VK_NULL_HANDLE) {
        vkCmdBindPipeline(ctx.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, backdrop_pipe_);
        terrain_->draw_backdrop(ctx, layout_, ref_eye, backdrop_material_);
    }
}

}  // namespace viper::render
