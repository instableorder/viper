#include "display_pass.hpp"

#include "material_table.hpp"
#include "shader_types.hpp"

#include <viper/core/log.hpp>

#include <algorithm>
#include <bit>
#include <format>

namespace viper::render {

namespace {

void barrier(VkCommandBuffer cmd, VkImage image, std::uint32_t mip, std::uint32_t count,
             VkImageLayout from, VkImageLayout to, VkPipelineStageFlags2 src_stage,
             VkAccessFlags2 src, VkPipelineStageFlags2 dst_stage, VkAccessFlags2 dst) {
    VkImageMemoryBarrier2 b{};
    b.sType = VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER_2;
    b.srcStageMask = src_stage;
    b.srcAccessMask = src;
    b.dstStageMask = dst_stage;
    b.dstAccessMask = dst;
    b.oldLayout = from;
    b.newLayout = to;
    b.srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
    b.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
    b.image = image;
    b.subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, mip, count, 0, 1};
    VkDependencyInfo d{};
    d.sType = VK_STRUCTURE_TYPE_DEPENDENCY_INFO;
    d.imageMemoryBarrierCount = 1;
    d.pImageMemoryBarriers = &b;
    vkCmdPipelineBarrier2(cmd, &d);
}

// The mip chain from level 0, drawn as a colour attachment: each level
// blitted from the one above. Every level ends in the colour attachment
// layout, where the render graph believes the image is (its next barrier
// takes the whole image on to the shaders).
void make_mips(VkCommandBuffer cmd, const Image& image) {
    constexpr VkImageLayout kAttach = VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL;
    constexpr VkImageLayout kSrc = VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL;
    constexpr VkImageLayout kDst = VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL;
    constexpr VkPipelineStageFlags2 kBlit = VK_PIPELINE_STAGE_2_BLIT_BIT;
    const std::uint32_t mips = image.mips;
    if (mips < 2) {
        return;
    }
    barrier(cmd, image.image, 0, 1, kAttach, kSrc, VK_PIPELINE_STAGE_2_COLOR_ATTACHMENT_OUTPUT_BIT,
            VK_ACCESS_2_COLOR_ATTACHMENT_WRITE_BIT, kBlit, VK_ACCESS_2_TRANSFER_READ_BIT);
    barrier(cmd, image.image, 1, mips - 1, VK_IMAGE_LAYOUT_UNDEFINED, kDst,
            VK_PIPELINE_STAGE_2_COLOR_ATTACHMENT_OUTPUT_BIT, VK_ACCESS_2_NONE, kBlit,
            VK_ACCESS_2_TRANSFER_WRITE_BIT);
    auto w = static_cast<std::int32_t>(image.extent.width);
    auto h = static_cast<std::int32_t>(image.extent.height);
    for (std::uint32_t m = 1; m < mips; ++m) {
        VkImageBlit blit{};
        blit.srcSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, m - 1, 0, 1};
        blit.srcOffsets[1] = {w, h, 1};
        w = std::max(1, w / 2);
        h = std::max(1, h / 2);
        blit.dstSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, m, 0, 1};
        blit.dstOffsets[1] = {w, h, 1};
        vkCmdBlitImage(cmd, image.image, kSrc, image.image, kDst, 1, &blit, VK_FILTER_LINEAR);
        barrier(cmd, image.image, m, 1, kDst, kSrc, kBlit, VK_ACCESS_2_TRANSFER_WRITE_BIT, kBlit,
                VK_ACCESS_2_TRANSFER_READ_BIT);
    }
    barrier(cmd, image.image, 0, mips, kSrc, kAttach, kBlit, VK_ACCESS_2_TRANSFER_WRITE_BIT,
            VK_PIPELINE_STAGE_2_COLOR_ATTACHMENT_OUTPUT_BIT,
            VK_ACCESS_2_COLOR_ATTACHMENT_READ_BIT | VK_ACCESS_2_COLOR_ATTACHMENT_WRITE_BIT);
}

}  // namespace

DisplayPass::DisplayPass(RenderContext& ctx) : ctx_(ctx) {
    Gpu& g = ctx_.gpu();
    const BindingDesc bindings[] = {
        {0, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, VK_SHADER_STAGE_VERTEX_BIT}};
    set_layout_ = create_set_layout(g, bindings);
    layout_ = ctx_.pipeline_layout(set_layout_);
    for (std::uint32_t i = 0; i < kFramesInFlight; ++i) {
        segments_[i] =
            g.create_buffer(sizeof(gpu::DisplaySegment) * kMaxSegments,
                            VK_BUFFER_USAGE_STORAGE_BUFFER_BIT, true, "display segments");
        sets_[i] = ctx_.allocate(set_layout_);
        if (segments_[i].buffer == VK_NULL_HANDLE || sets_[i] == VK_NULL_HANDLE) {
            return;
        }
        DescriptorWriter()
            .buffer(0, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, segments_[i])
            .write(ctx_.device(), sets_[i]);
    }
    if (layout_ == VK_NULL_HANDLE) {
        return;
    }
    GraphicsPipelineDesc d;
    d.vertex = "display.vert";
    d.fragment = "display.frag";
    d.layout = layout_;
    d.cull = VK_CULL_MODE_NONE;
    d.depth_test = false;
    d.depth_write = false;
    d.blend = GraphicsPipelineDesc::Blend::Additive;
    d.color_formats = {kFormat};
    pipe_ = create_graphics_pipeline(g, d);
    ok_ = pipe_ != VK_NULL_HANDLE;
}

DisplayPass::~DisplayPass() {
    for (Display& d : displays_) {
        retire(d);
    }
    Gpu& g = ctx_.gpu();
    g.destroy_later(pipe_);
    destroy_layout(ctx_.device(), layout_);
    destroy_layout(ctx_.device(), set_layout_);
    for (Buffer& b : segments_) {
        g.destroy_later(b);
    }
}

void DisplayPass::retire(Display& d) {
    ctx_.materials().remove_texture(d.slot);
    ctx_.gpu().destroy_later(d.target);
    ctx_.gpu().destroy_later(d.image);
}

void DisplayPass::extract(const Scene& scene, std::span<const CullView> /*cull*/,
                          std::uint32_t slot) {
    slot_ = slot % kFramesInFlight;
    if (!ok_) {
        return;
    }
    // Retire the displays the scene no longer has, or whose size changed.
    std::erase_if(displays_, [&](Display& d) {
        const auto it = std::find_if(scene.displays.begin(), scene.displays.end(),
                                     [&](const DisplayPicture& p) { return p.name == d.name; });
        const bool keep = it != scene.displays.end() && it->pixels.width == d.image.extent.width &&
                          it->pixels.height == d.image.extent.height;
        if (!keep) {
            retire(d);
        }
        return !keep;
    });
    auto* out = static_cast<gpu::DisplaySegment*>(segments_[slot_].mapped);
    std::uint32_t used = 0;
    for (const DisplayPicture& p : scene.displays) {
        auto it = std::find_if(displays_.begin(), displays_.end(),
                               [&](const Display& d) { return d.name == p.name; });
        if (it == displays_.end()) {
            if (p.pixels.width == 0 || p.pixels.height == 0) {
                continue;
            }
            Display d;
            d.name = p.name;
            ImageDesc desc;
            desc.format = kFormat;
            desc.extent = {p.pixels.width, p.pixels.height, 1};
            // Mipmapped: a display is often seen smaller than its image.
            desc.mips = static_cast<std::uint32_t>(
                std::bit_width(std::max(p.pixels.width, p.pixels.height)));
            desc.usage = VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_SAMPLED_BIT |
                         VK_IMAGE_USAGE_TRANSFER_SRC_BIT | VK_IMAGE_USAGE_TRANSFER_DST_BIT;
            d.image = ctx_.gpu().create_image(desc, std::format("display {}", p.name));
            if (d.image.image != VK_NULL_HANDLE) {
                d.target = ctx_.gpu().create_view(d.image, VK_IMAGE_VIEW_TYPE_2D, 0, 1);
            }
            d.slot = d.target != VK_NULL_HANDLE ? ctx_.materials().add_texture(d.image.view)
                                                : MaterialTable::kNone;
            if (d.slot == MaterialTable::kNone) {
                ctx_.gpu().destroy_later(d.target);
                ctx_.gpu().destroy(d.image);
                VIPER_LOG_WARN("render", "display {}: no image", p.name);
                continue;
            }
            displays_.push_back(std::move(d));
            it = displays_.end() - 1;
        }
        Display& d = *it;
        d.luminance = p.luminance * static_cast<float>(scene.settings.display_brightness);
        d.line_px = std::max(0.5F, 0.5F * p.line_px);
        const float sx = static_cast<float>(p.pixels.width) / std::max(p.extent.x, 1e-6F);
        const float sy = static_cast<float>(p.pixels.height) / std::max(p.extent.y, 1e-6F);
        d.first = used;
        const auto n =
            static_cast<std::uint32_t>(std::min<std::size_t>(p.lines.size(), kMaxSegments - used));
        for (std::uint32_t i = 0; i < n; ++i) {
            const DisplayLine& l = p.lines[i];
            out[used + i] = {{l.a.x * sx, l.a.y * sy, l.b.x * sx, l.b.y * sy},
                             {l.colour.x, l.colour.y, l.colour.z, 0.0F}};
        }
        d.count = n;
        used += n;
    }
}

std::optional<DisplayPass::Shown> DisplayPass::find(std::string_view name) const {
    for (const Display& d : displays_) {
        if (d.name == name) {
            return Shown{static_cast<int>(d.slot), d.luminance};
        }
    }
    return std::nullopt;
}

void DisplayPass::prepare(PrepareContext& ctx) {
    for (Display& d : displays_) {
        const gpu::DisplayPush push{
            {static_cast<float>(d.image.extent.width), static_cast<float>(d.image.extent.height)},
            d.line_px,
            0.0F};
        ctx.graph.add_pass(
            std::format("display ({})", d.name), {{&d.image, Use::ColorWrite}},
            {{&segments_[slot_], BufferUse::StorageReadGraphics}},
            [this, &d, push, set = sets_[slot_]](PassContext& c) {
                const VkExtent2D ext{d.image.extent.width, d.image.extent.height};
                VkRenderingAttachmentInfo color{};
                color.sType = VK_STRUCTURE_TYPE_RENDERING_ATTACHMENT_INFO;
                color.imageView = d.target;
                color.imageLayout = VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL;
                color.loadOp = VK_ATTACHMENT_LOAD_OP_CLEAR;
                color.storeOp = VK_ATTACHMENT_STORE_OP_STORE;
                VkRenderingInfo ri{};
                ri.sType = VK_STRUCTURE_TYPE_RENDERING_INFO;
                ri.renderArea = {{0, 0}, ext};
                ri.layerCount = 1;
                ri.colorAttachmentCount = 1;
                ri.pColorAttachments = &color;
                vkCmdBeginRendering(c.cmd, &ri);
                if (d.count > 0) {
                    const VkViewport vp{0.0F, 0.0F, push.size.x, push.size.y, 0.0F, 1.0F};
                    const VkRect2D sc{{0, 0}, ext};
                    vkCmdSetViewport(c.cmd, 0, 1, &vp);
                    vkCmdSetScissor(c.cmd, 0, 1, &sc);
                    vkCmdBindPipeline(c.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, pipe_);
                    vkCmdBindDescriptorSets(c.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, layout_, 1, 1,
                                            &set, 0, nullptr);
                    vkCmdPushConstants(c.cmd, layout_, VK_SHADER_STAGE_ALL, 0, sizeof(push), &push);
                    vkCmdDraw(c.cmd, 6, d.count, 0, d.first);
                    ++c.draws;
                    c.triangles += 2ULL * d.count;
                }
                vkCmdEndRendering(c.cmd);
                make_mips(c.cmd, d.image);
            });
    }
}

void DisplayPass::scene_uses(std::vector<ImageUse>& images,
                             std::vector<BufferAccess>& /*buffers*/) {
    for (Display& d : displays_) {
        images.push_back({&d.image, Use::SampledGraphics});
    }
}

}  // namespace viper::render
