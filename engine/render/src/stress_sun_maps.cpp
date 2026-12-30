#include "stress_sun_maps.hpp"

#include <viper/core/log.hpp>

#include <algorithm>
#include <cstring>
#include <format>
#include <string>

namespace viper::render {

namespace {

static_assert(VIPER_SUN_LEVELS == stress::kSunLevels);
static_assert(VIPER_SUN_USABLE_SHARE == stress::kSunUsableShare);
static_assert(static_cast<float>(VIPER_SUN_BLEND_SHARE) == stress::kSunBlendShare);
static_assert(static_cast<float>(VIPER_SUN_NORMAL_TEXELS) == stress::kSunNormalTexels);
static_assert(sizeof(stress::SunReceiver) == sizeof(gpu::SunShadow));

constexpr VkDeviceSize kCommandBytes = sizeof(VkDrawIndexedIndirectCommand);
// As in the stress pass's commands buffer: the instanced meshes' draws first.
constexpr VkDeviceSize kBlocksOffset = VIPER_STRESS_INSTANCED_SLOTS * kCommandBytes;
// A level's part of the readback: the blocks' count, then the instanced draws' commands.
constexpr VkDeviceSize kReadbackCommands = 16;
constexpr VkDeviceSize kReadbackLevel = kReadbackCommands + kBlocksOffset;

constexpr VkBufferUsageFlags kStorage = VK_BUFFER_USAGE_STORAGE_BUFFER_BIT;
constexpr VkBufferUsageFlags kRoundTrip =
    VK_BUFFER_USAGE_STORAGE_BUFFER_BIT | VK_BUFFER_USAGE_INDIRECT_BUFFER_BIT |
    VK_BUFFER_USAGE_TRANSFER_DST_BIT | VK_BUFFER_USAGE_TRANSFER_SRC_BIT;

bool filters_linearly(const Gpu& gpu, VkFormat format) {
    VkFormatProperties p{};
    vkGetPhysicalDeviceFormatProperties(gpu.physical(), format, &p);
    return (p.optimalTilingFeatures & VK_FORMAT_FEATURE_SAMPLED_IMAGE_FILTER_LINEAR_BIT) != 0;
}

}  // namespace

StressSunMaps::~StressSunMaps() {
    Gpu& g = ctx_.gpu();
    g.destroy_later(draw_pipe_);
    g.destroy_later(cull_pipe_);
    for (Level& l : level_) {
        for (VkDescriptorSet& s : l.sets) {
            ctx_.free_later(s);
        }
        for (Buffer* b : {&l.commands, &l.counters, &l.visible}) {
            g.destroy_later(*b);
        }
        for (Buffer& b : l.params) {
            g.destroy_later(b);
        }
        g.destroy_later(l.view);
    }
    for (Buffer& b : receivers_) {
        g.destroy_later(b);
    }
    for (Buffer& b : readback_) {
        g.destroy_later(b);
    }
    g.destroy_later(depth_);
    if (sampler_ != VK_NULL_HANDLE) {
        g.defer([d = ctx_.device(), s = sampler_] { vkDestroySampler(d, s, nullptr); });
    }
}

bool StressSunMaps::create(const StressGeometry& geometry, std::uint32_t size,
                           std::uint32_t levels) {
    Gpu& g = ctx_.gpu();
    geo_ = geometry;
    instanced_commands_.assign(geometry.instanced_commands.begin(),
                               geometry.instanced_commands.end());
    instanced_list_base_.assign(geometry.instanced_list_base.begin(),
                                geometry.instanced_list_base.end());
    size_ = size;
    levels_ = std::clamp<std::uint32_t>(levels, 1, stress::kSunLevels);

    ImageDesc d;
    d.format =
        filters_linearly(g, VK_FORMAT_D16_UNORM) ? VK_FORMAT_D16_UNORM : VK_FORMAT_D32_SFLOAT;
    d.extent = {size_, size_, 1};
    d.layers = levels_;
    d.usage = VK_IMAGE_USAGE_DEPTH_STENCIL_ATTACHMENT_BIT | VK_IMAGE_USAGE_SAMPLED_BIT;
    d.view_type = VK_IMAGE_VIEW_TYPE_2D_ARRAY;
    d.aspect = VK_IMAGE_ASPECT_DEPTH_BIT;
    depth_ = g.create_image(d, "sun maps");
    if (depth_.image == VK_NULL_HANDLE) {
        return false;
    }

    VkSamplerCreateInfo sci{};
    sci.sType = VK_STRUCTURE_TYPE_SAMPLER_CREATE_INFO;
    // D32 need not filter either: then each comparison is of one texel.
    const VkFilter filter = filters_linearly(g, d.format) ? VK_FILTER_LINEAR : VK_FILTER_NEAREST;
    sci.magFilter = filter;
    sci.minFilter = filter;
    sci.mipmapMode = VK_SAMPLER_MIPMAP_MODE_NEAREST;
    sci.addressModeU = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
    sci.addressModeV = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
    sci.addressModeW = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
    sci.compareEnable = VK_TRUE;
    sci.compareOp = VK_COMPARE_OP_GREATER_OR_EQUAL;  // reverse depth: the highest caster wins
    if (!vk_ok(vkCreateSampler(ctx_.device(), &sci, nullptr, &sampler_),
               "vkCreateSampler (sun maps)")) {
        return false;
    }

    const VkDeviceSize cmd_bytes = kBlocksOffset + std::max(1U, geo_.block_total) * kCommandBytes;
    const VkDeviceSize vis_bytes = std::max(1U, geo_.instanced_total) * sizeof(std::uint32_t);
    for (std::uint32_t i = 0; i < levels_; ++i) {
        Level& l = level_[i];
        l.view = g.create_view(depth_, VK_IMAGE_VIEW_TYPE_2D, i, 1);
        l.commands =
            g.create_buffer(cmd_bytes, kRoundTrip, false, std::format("sun commands {}", i));
        l.counters = g.create_buffer(16, kRoundTrip, false, std::format("sun counters {}", i));
        l.visible = g.create_buffer(vis_bytes, kStorage, false, std::format("sun visible {}", i));
        if (l.view == VK_NULL_HANDLE || l.commands.buffer == VK_NULL_HANDLE ||
            l.counters.buffer == VK_NULL_HANDLE || l.visible.buffer == VK_NULL_HANDLE) {
            return false;
        }
        for (std::size_t s = 0; s < kFramesInFlight; ++s) {
            l.params[s] = g.create_buffer(sizeof(gpu::StressCull), kStorage, true, "sun cull");
            l.sets[s] = ctx_.allocate(geo_.set_layout);
            if (l.params[s].mapped == nullptr || l.sets[s] == VK_NULL_HANDLE) {
                return false;
            }
            DescriptorWriter()
                .buffer(0, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, *geo_.instances)
                .buffer(1, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, *geo_.meshes)
                .buffer(2, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, l.params[s])
                .buffer(3, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, l.commands)
                .buffer(4, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, l.counters)
                .buffer(5, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, l.visible)
                .buffer(6, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, *geo_.materials)
                .write(ctx_.device(), l.sets[s]);
        }
    }
    for (std::size_t s = 0; s < kFramesInFlight; ++s) {
        receivers_[s] = g.create_buffer(sizeof(gpu::SunShadow), kStorage, true, "sun receiver");
        readback_[s] = g.create_buffer(levels_ * kReadbackLevel, VK_BUFFER_USAGE_TRANSFER_DST_BIT,
                                       true, "sun readback");
        if (receivers_[s].mapped == nullptr || readback_[s].mapped == nullptr) {
            return false;
        }
        std::memset(receivers_[s].mapped, 0, sizeof(gpu::SunShadow));
    }

    cull_pipe_ = create_compute_pipeline(g, "stress_cull.comp+SUN_CASTERS", geo_.layout);
    GraphicsPipelineDesc p;
    p.vertex = "stress_shadow.vert";  // no fragment shader: depth only
    p.layout = geo_.layout;
    p.cull = VK_CULL_MODE_NONE;
    p.depth_format = d.format;
    p.bindings = {{0, sizeof(stress::Vertex), VK_VERTEX_INPUT_RATE_VERTEX},
                  {1, sizeof(std::uint32_t), VK_VERTEX_INPUT_RATE_VERTEX}};
    p.attributes = {{0, 0, VK_FORMAT_R32G32B32_SFLOAT, 0}, {2, 1, VK_FORMAT_R32_UINT, 0}};
    draw_pipe_ = create_graphics_pipeline(g, p);
    return cull_pipe_ != VK_NULL_HANDLE && draw_pipe_ != VK_NULL_HANDLE;
}

void StressSunMaps::set_receiver(std::uint32_t slot, const stress::SunReceiver& receiver) {
    std::memcpy(receivers_[slot].mapped, &receiver, sizeof(receiver));
}

void StressSunMaps::write_frame_set(VkDescriptorSet set, std::uint32_t slot) const {
    DescriptorWriter()
        .image(kSunMaps, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, depth_.view,
               VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL, sampler_)
        .buffer(kSunShadowBuffer, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, receivers_[slot])
        .write(ctx_.device(), set);
}

void StressSunMaps::draw_level(PassContext& pass, const Level& level, std::uint32_t slot,
                               const gpu::SunMapPush& push) const {
    const VkCommandBuffer cmd = pass.cmd;
    const VkExtent2D extent{size_, size_};
    VkRenderingAttachmentInfo depth{};
    depth.sType = VK_STRUCTURE_TYPE_RENDERING_ATTACHMENT_INFO;
    depth.imageView = level.view;
    depth.imageLayout = VK_IMAGE_LAYOUT_DEPTH_ATTACHMENT_OPTIMAL;
    depth.loadOp = VK_ATTACHMENT_LOAD_OP_CLEAR;
    depth.storeOp = VK_ATTACHMENT_STORE_OP_STORE;
    depth.clearValue.depthStencil = {0.0F, 0};
    VkRenderingInfo ri{};
    ri.sType = VK_STRUCTURE_TYPE_RENDERING_INFO;
    ri.renderArea = {{0, 0}, extent};
    ri.layerCount = 1;
    ri.pDepthAttachment = &depth;
    vkCmdBeginRendering(cmd, &ri);
    const VkViewport viewport{0.0F, 0.0F, static_cast<float>(size_), static_cast<float>(size_),
                              0.0F, 1.0F};
    const VkRect2D scissor{{0, 0}, extent};
    vkCmdSetViewport(cmd, 0, 1, &viewport);
    vkCmdSetScissor(cmd, 0, 1, &scissor);
    vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, draw_pipe_);
    vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, geo_.layout, 1, 1,
                            &level.sets[slot], 0, nullptr);
    const VkBuffer streams[] = {geo_.vertices->buffer, geo_.vertex_instances->buffer};
    const VkDeviceSize starts[] = {0, 0};
    vkCmdBindVertexBuffers(cmd, 0, 2, streams, starts);
    vkCmdBindIndexBuffer(cmd, geo_.indices->buffer, 0, VK_INDEX_TYPE_UINT32);
    gpu::SunMapPush pc = push;
    {
        const DrawCount counted = pass.graph->count(cmd, "city sun maps", 1);
        if (geo_.block_total > 0) {
            vkCmdPushConstants(cmd, geo_.layout, VK_SHADER_STAGE_ALL, 0, sizeof(pc), &pc);
            if (geo_.count_draw) {
                vkCmdDrawIndexedIndirectCount(cmd, level.commands.buffer, kBlocksOffset,
                                              level.counters.buffer, 0, geo_.block_total,
                                              static_cast<std::uint32_t>(kCommandBytes));
            } else {
                vkCmdDrawIndexedIndirect(cmd, level.commands.buffer, kBlocksOffset,
                                         geo_.block_total,
                                         static_cast<std::uint32_t>(kCommandBytes));
            }
            ++pass.draws;
        }
        pc.instanced = 1;
        for (std::size_t s = 0; s < instanced_commands_.size(); ++s) {
            pc.list_base = instanced_list_base_[s];
            vkCmdPushConstants(cmd, geo_.layout, VK_SHADER_STAGE_ALL, 0, sizeof(pc), &pc);
            vkCmdDrawIndexedIndirect(cmd, level.commands.buffer, s * kCommandBytes, 1,
                                     static_cast<std::uint32_t>(kCommandBytes));
            ++pass.draws;
        }
    }
    vkCmdEndRendering(cmd);
}

void StressSunMaps::add_passes(PrepareContext& ctx, const stress::SunMaps& maps, bool trees,
                               const stress::CullParams* view) {
    const std::uint32_t slot = ctx.slot % kFramesInFlight;
    const auto first = static_cast<std::uint32_t>(maps.first);
    const std::uint32_t count = std::min(static_cast<std::uint32_t>(maps.count), levels_);
    std::vector<BufferAccess> cleared;
    for (std::uint32_t i = first; i < count; ++i) {
        cleared.push_back({&level_[i].counters, BufferUse::TransferDst});
        cleared.push_back({&level_[i].commands, BufferUse::TransferDst});
    }
    ctx.graph.add_pass(
        "shadow clear", {}, std::move(cleared), [this, first, count](PassContext& c) {
            for (std::uint32_t i = first; i < count; ++i) {
                vkCmdFillBuffer(c.cmd, level_[i].counters.buffer, 0, VK_WHOLE_SIZE, 0);
                if (!instanced_commands_.empty()) {
                    vkCmdUpdateBuffer(c.cmd, level_[i].commands.buffer, 0,
                                      instanced_commands_.size() * kCommandBytes,
                                      instanced_commands_.data());
                }
                if (!geo_.count_draw && geo_.block_total > 0) {
                    // The draw takes every slot: the ones the cull does not fill
                    // must draw nothing.
                    vkCmdFillBuffer(c.cmd, level_[i].commands.buffer, kBlocksOffset,
                                    VkDeviceSize{geo_.block_total} * kCommandBytes, 0);
                }
            }
        });

    for (std::uint32_t i = first; i < count; ++i) {
        Level& l = level_[i];
        const stress::CasterParams params =
            stress::make_caster_params(maps, static_cast<int>(i), trees, view);
        gpu::StressCull u{};
        static_assert(sizeof(u.planes) == sizeof(params.view.planes) &&
                      sizeof(u.box) == sizeof(params.box));
        std::memcpy(u.planes.data(), params.view.planes.data(), sizeof(u.planes));
        std::memcpy(u.box.data(), params.box.data(), sizeof(u.box));
        u.limits = {params.min_height, params.trees ? 1.0F : 0.0F, stress::kSunLowBuildingM, 0.0F};
        u.instances = static_cast<int>(geo_.block_total + geo_.instanced_total);
        u.eyes = static_cast<int>(params.view.eyes);
        std::memcpy(l.params[slot].mapped, &u, sizeof(u));

        ctx.graph.add_pass(std::format("shadow cull {}", i), {},
                           {{geo_.instances, BufferUse::StorageReadCompute},
                            {geo_.meshes, BufferUse::StorageReadCompute},
                            {&l.params[slot], BufferUse::StorageReadCompute},
                            {&l.commands, BufferUse::StorageReadWriteCompute},
                            {&l.counters, BufferUse::StorageReadWriteCompute},
                            {&l.visible, BufferUse::StorageWriteCompute}},
                           [this, &l, slot, frame_set = ctx.frame_set](PassContext& c) {
                               const VkDescriptorSet sets[] = {frame_set, l.sets[slot]};
                               vkCmdBindPipeline(c.cmd, VK_PIPELINE_BIND_POINT_COMPUTE, cull_pipe_);
                               vkCmdBindDescriptorSets(c.cmd, VK_PIPELINE_BIND_POINT_COMPUTE,
                                                       geo_.layout, 0, 2, sets, 0, nullptr);
                               vkCmdDispatch(c.cmd, geo_.cull_groups, 1, 1);
                               c.dispatch_groups += geo_.cull_groups;
                           });

        const stress::SunLevel& box = maps.levels[i];
        gpu::SunMapPush push{};
        push.box = {static_cast<float>(box.centre_x), static_cast<float>(box.centre_y),
                    static_cast<float>(2.0 / box.width), params.min_height};
        push.sun = {static_cast<float>(maps.c_x), static_cast<float>(maps.c_y),
                    static_cast<float>(maps.z_min),
                    static_cast<float>(1.0 / (maps.z_max - maps.z_min))};
        ctx.graph.add_pass(
            std::format("shadow draw {}", i), {{&depth_, Use::DepthWrite}},
            {{geo_.vertices, BufferUse::Vertex},
             {geo_.vertex_instances, BufferUse::Vertex},
             {geo_.indices, BufferUse::Index},
             {geo_.instances, BufferUse::StorageReadGraphics},
             {&l.visible, BufferUse::StorageReadGraphics},
             {&l.commands, BufferUse::Indirect},
             {&l.counters, BufferUse::Indirect}},
            [this, &l, slot, push](PassContext& c) { draw_level(c, l, slot, push); });
    }

    std::vector<BufferAccess> copied{{&readback_[slot], BufferUse::TransferDst}};
    for (std::uint32_t i = first; i < count; ++i) {
        copied.push_back({&level_[i].counters, BufferUse::TransferSrc});
        copied.push_back({&level_[i].commands, BufferUse::TransferSrc});
    }
    ctx.graph.add_pass(
        "shadow readback", {}, std::move(copied), [this, slot, first, count](PassContext& c) {
            for (std::uint32_t i = first; i < count; ++i) {
                const VkDeviceSize at = i * kReadbackLevel;
                const VkBufferCopy blocks{0, at, 4};
                vkCmdCopyBuffer(c.cmd, level_[i].counters.buffer, readback_[slot].buffer, 1,
                                &blocks);
                const VkBufferCopy instanced{0, at + kReadbackCommands, kBlocksOffset};
                vkCmdCopyBuffer(c.cmd, level_[i].commands.buffer, readback_[slot].buffer, 1,
                                &instanced);
            }
        });
    ctx.graph.add_pass("shadow readback out", {}, {{&readback_[slot], BufferUse::HostRead}}, {});
    culled_[slot] = 0;
    for (std::uint32_t i = first; i < count; ++i) {
        culled_[slot] |= 1U << i;
    }
}

bool StressSunMaps::read_back(std::uint32_t slot, Counts& out) {
    const std::uint32_t culled = culled_[slot];
    culled_[slot] = 0;
    if (culled == 0) {
        return false;
    }
    out = {};
    const auto* mem = static_cast<const std::uint8_t*>(readback_[slot].mapped);
    const auto read32 = [mem](VkDeviceSize at) {
        std::uint32_t v = 0;
        std::memcpy(&v, mem + at, sizeof(v));
        return v;
    };
    for (std::uint32_t i = 0; i < levels_; ++i) {
        if ((culled & (1U << i)) == 0) {
            continue;
        }
        const VkDeviceSize at = i * kReadbackLevel;
        out.blocks[i] = read32(at);
        for (std::size_t s = 0; s < instanced_commands_.size(); ++s) {
            out.trees[i] += read32(at + kReadbackCommands + s * kCommandBytes + 4);
        }
    }
    return true;
}

}  // namespace viper::render
