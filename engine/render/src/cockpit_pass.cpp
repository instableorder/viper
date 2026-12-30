#include "cockpit_pass.hpp"

#include "display_pass.hpp"
#include "material_table.hpp"

#include <viper/render/cockpit.hpp>

#include <cstring>

namespace viper::render {

CockpitPass::CockpitPass(RenderContext& ctx, const DisplayPass& displays)
    : ctx_(ctx), displays_(displays) {
    const CockpitMesh mesh = build_cockpit(15.0, -15.0, 5.0);
    // One buffer: opaque parts, screens, glass.
    std::vector<CockpitVertex> all = mesh.opaque;
    opaque_count_ = static_cast<std::uint32_t>(all.size());
    screens_first_ = opaque_count_;
    all.insert(all.end(), mesh.screens.begin(), mesh.screens.end());
    for (const CockpitScreen& sc : mesh.screen_list) {
        screens_.push_back({sc.display, screens_first_ + sc.first});
    }
    all.insert(all.end(), mesh.glass.begin(), mesh.glass.end());
    glass_count_ = static_cast<std::uint32_t>(mesh.glass.size());
    const std::size_t bytes = all.size() * sizeof(CockpitVertex);
    vertices_ = ctx_.gpu().create_buffer(bytes, VK_BUFFER_USAGE_VERTEX_BUFFER_BIT, true,
                                         "cockpit vertices");
    set_layout_ = create_set_layout(ctx_.gpu(), {});
    set_ = ctx_.allocate(set_layout_);
    layout_ = ctx_.pipeline_layout(set_layout_, true);
    if (vertices_.buffer == VK_NULL_HANDLE || layout_ == VK_NULL_HANDLE || set_ == VK_NULL_HANDLE) {
        return;
    }
    std::memcpy(vertices_.mapped, all.data(), bytes);
    ok_ = true;
}

CockpitPass::~CockpitPass() {
    const VkDevice d = ctx_.device();
    pipes_.destroy_all(ctx_.gpu());
    destroy_layout(d, layout_);
    destroy_layout(d, set_layout_);
    ctx_.gpu().destroy(vertices_);
}

bool CockpitPass::create_pipelines(const TargetFormat& format) {
    if (pipes_.contains(format)) {
        return true;
    }
    Pipes pipes;
    GraphicsPipelineDesc p;
    p.vertex = "cockpit.vert";
    const std::string shader =
        format.mesh_shader(format.has_velocity() ? "cockpit_velocity.frag" : "cockpit.frag");
    p.fragment = shader;
    p.layout = layout_;
    p.cull = VK_CULL_MODE_NONE;  // placeholder geometry has no consistent winding
    p.color_formats = format.color_formats();
    p.write_masks = format.write_masks(true);
    p.depth_format = format.depth;
    p.view_mask = format.view_mask();
    p.samples = format.samples;
    p.bindings = {{0, sizeof(CockpitVertex), VK_VERTEX_INPUT_RATE_VERTEX}};
    p.attributes = {{0, 0, VK_FORMAT_R32G32B32_SFLOAT, 0},
                    {1, 0, VK_FORMAT_R32G32B32_SFLOAT, 12},
                    {2, 0, VK_FORMAT_R8G8B8A8_UNORM, 24},
                    {3, 0, VK_FORMAT_R32G32_SFLOAT, 28}};
    pipes.opaque = create_graphics_pipeline(ctx_.gpu(), p);
    p.depth_write = false;
    p.blend = GraphicsPipelineDesc::Blend::Alpha;
    p.fragment = "cockpit.frag";  // glass leaves the velocity of what is behind it
    p.write_masks = format.write_masks(false);
    pipes.glass = create_graphics_pipeline(ctx_.gpu(), p);
    const bool ok = pipes.opaque != VK_NULL_HANDLE && pipes.glass != VK_NULL_HANDLE;
    pipes_.add(format, pipes);
    return ok;
}

void CockpitPass::retain_pipelines(std::span<const TargetFormat> used) {
    pipes_.retain(ctx_.gpu(), used);
}

void CockpitPass::extract(const Scene& scene, std::span<const CullView> /*cull*/,
                          std::uint32_t /*slot*/) {
    visible_ = scene.cockpit;
    for (Screen& sc : screens_) {
        const auto shown = displays_.find(sc.display);
        sc.push.display = shown ? shown->slot : -1;
        sc.push.display_luminance = shown ? shown->luminance : 0.0F;
    }
}

void CockpitPass::scene_uses(std::vector<ImageUse>& /*images*/,
                             std::vector<BufferAccess>& buffers) {
    if (visible_) {
        buffers.push_back({&vertices_, BufferUse::Vertex});
    }
}

void CockpitPass::draw(PassContext& ctx, VkDescriptorSet frame_set, VkPipeline pipe,
                       std::uint32_t first, std::uint32_t count,
                       const gpu::CockpitPush& push) const {
    if (pipe == VK_NULL_HANDLE || count == 0) {
        return;
    }
    const VkDeviceSize zero = 0;
    vkCmdBindPipeline(ctx.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, pipe);
    const VkDescriptorSet sets[] = {frame_set, set_, ctx_.materials().set()};
    vkCmdBindDescriptorSets(ctx.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, layout_, 0, 3, sets, 0,
                            nullptr);
    vkCmdPushConstants(ctx.cmd, layout_, VK_SHADER_STAGE_ALL, 0, sizeof(push), &push);
    vkCmdBindVertexBuffers(ctx.cmd, 0, 1, &vertices_.buffer, &zero);
    vkCmdDraw(ctx.cmd, count, 1, first, 0);
    ++ctx.draws;
    ctx.triangles += count / 3;
}

void CockpitPass::draw_scene(PassContext& pass, const ViewContext& view) const {
    const Pipes* p = pipes_.find(view.target.format);
    if (!visible_ || p == nullptr) {
        return;
    }
    const gpu::CockpitPush none{-1, 0.0F, 0.0F, 0.0F};
    draw(pass, view.frame_set, p->opaque, 0, opaque_count_, none);
    for (const Screen& sc : screens_) {
        draw(pass, view.frame_set, p->opaque, sc.first, 6, sc.push);
    }
}

void CockpitPass::draw_blended(PassContext& pass, const ViewContext& view) const {
    const Pipes* p = pipes_.find(view.target.format);
    if (!visible_ || p == nullptr) {
        return;
    }
    const gpu::CockpitPush none{-1, 0.0F, 0.0F, 0.0F};
    draw(pass, view.frame_set, p->glass,
         screens_first_ + 6 * static_cast<std::uint32_t>(screens_.size()), glass_count_, none);
}

}  // namespace viper::render
