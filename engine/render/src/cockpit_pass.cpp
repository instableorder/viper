#include "cockpit_pass.hpp"

#include <viper/render/cockpit.hpp>

#include <cstring>

namespace viper::render {

CockpitPass::CockpitPass(RenderContext& ctx) : ctx_(ctx) {
    const CockpitMesh mesh = build_cockpit(15.0, -15.0, 5.0);
    opaque_count_ = static_cast<std::uint32_t>(mesh.opaque.size());
    glass_count_ = static_cast<std::uint32_t>(mesh.glass.size());
    const std::size_t opaque_bytes = mesh.opaque.size() * sizeof(CockpitVertex);
    const std::size_t glass_bytes = mesh.glass.size() * sizeof(CockpitVertex);
    vertices_ = ctx_.gpu().create_buffer(
        opaque_bytes + glass_bytes, VK_BUFFER_USAGE_VERTEX_BUFFER_BIT, true, "cockpit vertices");
    layout_ = ctx_.pipeline_layout(VK_NULL_HANDLE);
    if (vertices_.buffer == VK_NULL_HANDLE || layout_ == VK_NULL_HANDLE) {
        return;
    }
    std::memcpy(vertices_.mapped, mesh.opaque.data(), opaque_bytes);
    std::memcpy(static_cast<std::uint8_t*>(vertices_.mapped) + opaque_bytes, mesh.glass.data(),
                glass_bytes);
    ok_ = true;
}

CockpitPass::~CockpitPass() {
    const VkDevice d = ctx_.device();
    pipes_.destroy_all(ctx_.gpu());
    destroy_layout(d, layout_);
    ctx_.gpu().destroy(vertices_);
}

bool CockpitPass::create_pipelines(const TargetFormat& format) {
    if (pipes_.contains(format)) {
        return true;
    }
    Pipes pipes;
    GraphicsPipelineDesc p;
    p.vertex = "cockpit.vert";
    p.fragment = "cockpit.frag";
    p.layout = layout_;
    p.cull = VK_CULL_MODE_NONE;  // placeholder geometry has no consistent winding
    p.color_formats = format.color_formats();
    p.write_masks = format.write_masks(true);
    if (format.has_velocity()) {
        p.fragment = "cockpit_velocity.frag";
    }
    p.depth_format = format.depth;
    p.view_mask = format.view_mask();
    p.samples = format.samples;
    p.bindings = {{0, sizeof(CockpitVertex), VK_VERTEX_INPUT_RATE_VERTEX}};
    p.attributes = {{0, 0, VK_FORMAT_R32G32B32_SFLOAT, 0},
                    {1, 0, VK_FORMAT_R32G32B32_SFLOAT, 12},
                    {2, 0, VK_FORMAT_R8G8B8A8_UNORM, 24}};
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
}

void CockpitPass::scene_uses(std::vector<ImageUse>& /*images*/,
                             std::vector<BufferAccess>& buffers) {
    if (visible_) {
        buffers.push_back({&vertices_, BufferUse::Vertex});
    }
}

void CockpitPass::draw(PassContext& ctx, VkDescriptorSet frame_set, VkPipeline pipe,
                       std::uint32_t first, std::uint32_t count) const {
    if (pipe == VK_NULL_HANDLE || count == 0) {
        return;
    }
    const VkDeviceSize zero = 0;
    vkCmdBindPipeline(ctx.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, pipe);
    vkCmdBindDescriptorSets(ctx.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, layout_, 0, 1, &frame_set, 0,
                            nullptr);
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
    draw(pass, view.frame_set, p->opaque, 0, opaque_count_);
    draw(pass, view.frame_set, p->glass, opaque_count_, glass_count_);
}

}  // namespace viper::render
