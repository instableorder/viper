#include "terrain_pass.hpp"

#include "material_table.hpp"

#include <viper/core/log.hpp>

#include <algorithm>
#include <array>
#include <cstddef>
#include <string_view>

namespace viper::render {

namespace {

// By stress::SunFilter.
constexpr std::array<std::string_view, stress::kSunFilters.size()> kShadowedShaders{
    "terrain.frag+SUN_SHADOWS", "terrain.frag+SUN_SHADOWS+SUN_NARROW",
    "terrain.frag+SUN_SHADOWS+SUN_TWO", "terrain.frag+SUN_SHADOWS+SUN_MIXED"};

}  // namespace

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
    // Detail materials tile: repeat, anisotropic.
    sci.addressModeU = VK_SAMPLER_ADDRESS_MODE_REPEAT;
    sci.addressModeV = VK_SAMPLER_ADDRESS_MODE_REPEAT;
    if (!vk_ok(vkCreateSampler(ctx_.device(), &sci, nullptr, &repeat_sampler_),
               "vkCreateSampler (terrain detail)")) {
        return;
    }
    // Surface classes: integers, read with texelFetch (no filtering).
    sci.magFilter = VK_FILTER_NEAREST;
    sci.minFilter = VK_FILTER_NEAREST;
    sci.mipmapMode = VK_SAMPLER_MIPMAP_MODE_NEAREST;
    sci.anisotropyEnable = VK_FALSE;
    sci.addressModeU = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
    sci.addressModeV = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
    if (!vk_ok(vkCreateSampler(ctx_.device(), &sci, nullptr, &nearest_sampler_),
               "vkCreateSampler (terrain classes)")) {
        return;
    }

    constexpr VkShaderStageFlags kBoth = VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT;
    const BindingDesc bindings[] = {
        {0, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, VK_SHADER_STAGE_FRAGMENT_BIT},
        {1, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, kBoth},
        {2, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, kBoth},
        {3, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, kBoth},
        {4, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, VK_SHADER_STAGE_FRAGMENT_BIT},
        {5, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, VK_SHADER_STAGE_FRAGMENT_BIT},
        {6, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, VK_SHADER_STAGE_FRAGMENT_BIT},
        {7, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, VK_SHADER_STAGE_FRAGMENT_BIT},
        {8, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, VK_SHADER_STAGE_FRAGMENT_BIT},
        {9, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, VK_SHADER_STAGE_FRAGMENT_BIT},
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
        .image(1, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, terrain_->heights().view,
               VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL, nearest_sampler_)
        .buffer(2, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, terrain_->slot_buffer())
        .buffer(3, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, terrain_->instance_buffer())
        .image(4, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, terrain_->horizon().view,
               VK_IMAGE_LAYOUT_GENERAL, ctx_.linear_clamp())
        .image(5, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, terrain_->classes().view,
               VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL, nearest_sampler_)
        .image(6, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, terrain_->detail_albedo().view,
               VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL, repeat_sampler_)
        .image(7, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, terrain_->detail_normal().view,
               VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL, repeat_sampler_)
        .buffer(8, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, terrain_->detail_buffer())
        .image(9, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, terrain_->sharp_albedo().view,
               VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL, sampler_)
        .write(ctx_.device(), set_);

    if (terrain_->shadows()) {
        const BindingDesc sb[] = {
            {0, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, VK_SHADER_STAGE_COMPUTE_BIT},
            {1, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, VK_SHADER_STAGE_COMPUTE_BIT},
            {2, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, VK_SHADER_STAGE_COMPUTE_BIT},
            {3, VK_DESCRIPTOR_TYPE_STORAGE_IMAGE, VK_SHADER_STAGE_COMPUTE_BIT},
        };
        shadow_set_layout_ = create_set_layout(g, sb);
        shadow_layout_ = ctx_.pipeline_layout(shadow_set_layout_);
        shadow_set_ = ctx_.allocate(shadow_set_layout_);
        if (shadow_set_ == VK_NULL_HANDLE || shadow_layout_ == VK_NULL_HANDLE) {
            return;
        }
        DescriptorWriter()
            .image(0, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, terrain_->heights().view,
                   VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL, sampler_)
            .buffer(1, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, terrain_->slot_buffer())
            .image(2, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, terrain_->shadow_field().view,
                   VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL, ctx_.linear_clamp())
            .image(3, VK_DESCRIPTOR_TYPE_STORAGE_IMAGE, terrain_->horizon().view,
                   VK_IMAGE_LAYOUT_GENERAL)
            .write(ctx_.device(), shadow_set_);
        shadow_pipe_ = create_compute_pipeline(g, "terrain_horizon.comp", shadow_layout_);
        if (shadow_pipe_ == VK_NULL_HANDLE) {
            return;
        }
    }
    ok_ = true;
}

TerrainPass::~TerrainPass() {
    const VkDevice d = ctx_.device();
    ctx_.materials().remove_material(backdrop_material_);
    terrain_.reset();
    pipes_.destroy_all(ctx_.gpu());
    destroy_layout(d, layout_);
    destroy_layout(d, set_layout_);
    destroy_pipeline(d, shadow_pipe_);
    destroy_layout(d, shadow_layout_);
    destroy_layout(d, shadow_set_layout_);
    if (sampler_ != VK_NULL_HANDLE) {
        vkDestroySampler(d, sampler_, nullptr);
    }
    for (VkSampler smp : {repeat_sampler_, nearest_sampler_}) {
        if (smp != VK_NULL_HANDLE) {
            vkDestroySampler(d, smp, nullptr);
        }
    }
    for (Buffer& b : staging_) {
        ctx_.gpu().destroy(b);
    }
}

void TerrainPass::extract(const Scene& scene, std::span<const CullView> cull, std::uint32_t slot) {
    // Level of detail from the main view: distances from the middle of its
    // eyes, cell size on screen from its resolution. Every view (both eyes,
    // mirrors) then draws the same mesh.
    sim::Vec3 eye{};
    double ppt = 1000.0;
    const std::size_t main_views = std::min(scene.views.size(), cull.size());
    if (main_views > 0) {
        ppt = 0.0;
        for (std::size_t i = 0; i < main_views; ++i) {
            eye = eye + cull[i].eye;
            ppt = std::max(ppt, cull[i].pixels_per_tangent);
        }
        eye = eye * (1.0 / static_cast<double>(main_views));
    }
    terrain_->set_sun(scene.sun_dir);
    terrain_->set_lod_pixels(scene.settings.terrain_lod_pixels);
    terrain_->set_mesh(scene.settings.terrain_mesh, scene.settings.terrain_mesh_pixels);
    terrain_->update(cull, eye, ppt, slot);
}

void TerrainPass::prepare(PrepareContext& ctx) {
    Buffer& staging = staging_[ctx.slot % kFramesInFlight];
    if (terrain_->prepare_upload(staging, ctx.budget.upload_bytes, ctx.budget.cpu_ms)) {
        ctx.graph.add_pass("terrain upload", {},
                           {{&staging, BufferUse::TransferSrc},
                            {&terrain_->slot_buffer(), BufferUse::TransferDst}},
                           [this](PassContext& c) { terrain_->record_upload(c.cmd); });
    }
    add_shadow_pass(ctx);
}

void TerrainPass::add_shadow_pass(PrepareContext& ctx) {
    if (shadow_pipe_ == VK_NULL_HANDLE || terrain_->shadow_jobs().empty()) {
        return;
    }
    // The node heights arrive by the upload pass (its barriers include the
    // compute stage); the horizon layers are tracked here.
    ctx.graph.add_pass(
        "terrain shadows", {}, {{&terrain_->slot_buffer(), BufferUse::StorageReadCompute}},
        [this, frame_set = ctx.frame_set](PassContext& c) {
            // Earlier frames' terrain draws read the layers rewritten here.
            memory_barrier(c.cmd, VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT, VK_ACCESS_2_NONE,
                           VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
                           VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT);
            const VkDescriptorSet sets[] = {frame_set, shadow_set_};
            vkCmdBindPipeline(c.cmd, VK_PIPELINE_BIND_POINT_COMPUTE, shadow_pipe_);
            vkCmdBindDescriptorSets(c.cmd, VK_PIPELINE_BIND_POINT_COMPUTE, shadow_layout_, 0, 2,
                                    sets, 0, nullptr);
            const float4 scale = terrain_->field_scale();
            constexpr std::uint32_t kGroups = TerrainRenderer::kHorizonSize / 8;
            for (const TerrainRenderer::ShadowJob& j : terrain_->shadow_jobs()) {
                const std::array<float4, 3> push{
                    j.rect, j.step, float4{static_cast<float>(j.slot), scale.x, scale.y, 0.0F}};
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

void TerrainPass::scene_uses(std::vector<ImageUse>& /*images*/,
                             std::vector<BufferAccess>& buffers) {
    // The albedo and height arrays keep their read layout; uploads change
    // single layers and restore them (TerrainRenderer::record_upload). The
    // instance list is written by the host before the frame is submitted.
    buffers.push_back({&terrain_->slot_buffer(), BufferUse::StorageReadGraphics});
}

void TerrainPass::retain_pipelines(std::span<const TargetFormat> used) {
    pipes_.retain(ctx_.gpu(), used);
}

bool TerrainPass::create_pipelines(const TargetFormat& format) {
    if (pipes_.contains(format)) {
        return true;
    }
    Pipes pipes;
    GraphicsPipelineDesc d;
    d.vertex = "terrain.vert";  // no vertex input: the grid is implicit
    d.fragment = "terrain.frag";
    d.layout = layout_;
    d.cull = VK_CULL_MODE_NONE;
    d.color_formats = format.color_formats();
    d.write_masks = format.write_masks(false);  // the static world: no velocity
    d.depth_format = format.depth;
    d.view_mask = format.view_mask();
    d.samples = format.samples;
    pipes.nodes = create_graphics_pipeline(ctx_.gpu(), d);
    bool shadowed_ok = true;
    for (std::size_t i = 0; i < kShadowedShaders.size(); ++i) {
        d.fragment = kShadowedShaders[i];
        pipes.nodes_shadowed[i] = create_graphics_pipeline(ctx_.gpu(), d);
        shadowed_ok = shadowed_ok && pipes.nodes_shadowed[i] != VK_NULL_HANDLE;
    }
    d.vertex = "backdrop.vert";
    d.fragment = "backdrop.frag";
    d.bindings = {{0, sizeof(TerrainRenderer::Vertex), VK_VERTEX_INPUT_RATE_VERTEX}};
    d.attributes = {{0, 0, VK_FORMAT_R32G32B32_SFLOAT, 0},
                    {1, 0, VK_FORMAT_R8G8B8A8_SNORM, 12},
                    {2, 0, VK_FORMAT_R16G16_UNORM, 16}};
    pipes.backdrop = create_graphics_pipeline(ctx_.gpu(), d);
    const bool ok =
        pipes.nodes != VK_NULL_HANDLE && shadowed_ok && pipes.backdrop != VK_NULL_HANDLE;
    pipes_.add(format, pipes);
    return ok;
}

void TerrainPass::draw_scene(PassContext& pass, const ViewContext& view) const {
    const Pipes* p = pipes_.find(view.target.format);
    if (p == nullptr) {
        return;
    }
    const VkDescriptorSet sets[] = {view.frame_set, set_, ctx_.materials().set()};
    const VkPipeline nodes = view.sun_shadows
                                 ? p->nodes_shadowed[static_cast<std::size_t>(*view.sun_shadows)]
                                 : p->nodes;
    vkCmdBindPipeline(pass.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, nodes);
    vkCmdBindDescriptorSets(pass.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, layout_, 0, 3, sets, 0,
                            nullptr);
    terrain_->draw(pass, layout_, view.ref_eye);
    // Near to far: the backdrop after the nodes it surrounds.
    vkCmdBindPipeline(pass.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, p->backdrop);
    terrain_->draw_backdrop(pass, layout_, view.ref_eye, backdrop_material_);
}

}  // namespace viper::render
