#include "fire_pass.hpp"

#include "shader_types.hpp"

#include <viper/core/log.hpp>
#include <viper/render/clouds.hpp>
#include <viper/render/fires.hpp>
#include <viper/sim/geo.hpp>

#include <algorithm>
#include <cmath>
#include <cstring>
#include <fire_shape.h>
#include <format>
#include <limits>
#include <string>
#include <utility>

namespace viper::render {

namespace {

constexpr std::size_t kMostFires = 256;  // in a frame; no more than the nearest

static_assert(std::tuple_size_v<decltype(fires::Boxes::boxes)> == VIPER_FIRE_BOXES);
static_assert(gpu::SMOKE_NOISE == static_cast<float>(fires::kNoiseSize));

// Of the clouds at a place.
struct Clouds {
    double begin;       // where they begin or, if there are none, would (m above the ellipsoid)
    double smoke_ends;  // and up to where there is smoke
};
Clouds clouds_at(const clouds::Weather& sky, std::span<const clouds::Place> places,
                 const std::array<double, 2>& drift, const sim::Vec3& at) {
    const sim::geo::Geodetic geo = sim::geo::to_geodetic(at);
    const sim::Vec3 up = -sim::geo::ned_frame(geo.latitude, geo.longitude).down;
    const clouds::FieldEye field =
        clouds::field_eye(at, up, geo.height.si(), Atmosphere::kBottomRadiusKm * 1e3,
                          static_cast<double>(VIPER_AROUND_M), drift);
    const clouds::Place place = clouds::place_at(places, field.place[0], field.place[1]);
    const auto range = clouds::cloudy(sky, {&place, 1});
    const float begin = range ? (*range)[0] : place.base;
    const auto base = static_cast<double>(sky.base);
    return {base + static_cast<double>(begin),
            base + static_cast<double>(clouds::smoke_ends(sky, place))};
}

// 0..1, another one for each fire, whatever others there are.
double number_of(const sim::Vec3& position) {
    std::uint64_t h = 0;
    for (const double metres : {position.x, position.y, position.z}) {
        h = (h ^ static_cast<std::uint64_t>(std::llround(metres))) * 0x9E3779B97F4A7C15U;
    }
    return static_cast<double>(h >> 40U) / static_cast<double>(1U << 24U);
}

// As the shaders take it. `ceiling`: how high over the fire there is smoke (m).
gpu::Fire described(const GroundFire& f, const sim::Vec3& along, const sim::Vec3& up,
                    const fires::Rise& rise, double ceiling, double seconds) {
    const double number = number_of(f.position);
    // How far something has come that moves at this speed, less whole repeats of the noise.
    constexpr auto kRepeats = static_cast<double>(gpu::SMOKE_REPEATS_M);
    const auto moved = [&](double speed) {
        return static_cast<float>(std::fmod(speed * seconds + number * kRepeats, kRepeats));
    };
    constexpr auto kRises = static_cast<double>(gpu::SMOKE_RISES);
    constexpr double kFlames = 5.0;  // m/s in their noise, which is drawn out to twice that
    const fires::Boxes boxes = fires::boxes(f.width, rise);
    gpu::Fire to{};
    to.along = to_float4(along, static_cast<float>(rise.bend));
    to.up = to_float4(up, static_cast<float>(std::min(ceiling, 1.0e5)));
    to.look = {static_cast<float>(f.width), static_cast<float>(std::clamp(f.soot, 0.0, 1.0)),
               static_cast<float>(rise.way), static_cast<float>(number)};
    to.moved = {moved(kRises), moved(kFlames),
                static_cast<float>(std::fmod(seconds, static_cast<double>(gpu::SMOKE_SWAY_S))),
                0.0F};
    to.line = {boxes.ahead, boxes.up, 0.0F, 0.0F};
    for (std::size_t i = 0; i < boxes.boxes.size(); ++i) {
        const fires::Boxes::Box& b = boxes.boxes[i];
        to.low[i] = {b.low.x, b.low.y, b.low.z, 0.0F};
        to.high[i] = {b.high.x, b.high.y, b.high.z, 0.0F};
    }
    return to;
}

}  // namespace

FirePass::FirePass(RenderContext& ctx, Atmosphere& atmosphere)
    : ctx_(ctx), atmosphere_(atmosphere) {
    const BindingDesc bindings[] = {
        {0, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, VK_SHADER_STAGE_FRAGMENT_BIT},
        {1, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER,
         VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT}};
    set_layout_ = create_set_layout(ctx_.gpu(), bindings);
    layout_ = ctx_.pipeline_layout(set_layout_);
    VkSamplerCreateInfo sci{};
    sci.sType = VK_STRUCTURE_TYPE_SAMPLER_CREATE_INFO;
    sci.magFilter = VK_FILTER_LINEAR;
    sci.minFilter = VK_FILTER_LINEAR;
    sci.mipmapMode = VK_SAMPLER_MIPMAP_MODE_LINEAR;
    sci.maxLod = VK_LOD_CLAMP_NONE;  // and repeats, which is 0
    if (!vk_ok(vkCreateSampler(ctx_.device(), &sci, nullptr, &sampler_),
               "vkCreateSampler (fires)") ||
        layout_ == VK_NULL_HANDLE) {
        return;
    }
    for (std::size_t slot = 0; slot < sets_.size(); ++slot) {
        fires_[slot] = ctx_.gpu().create_buffer(kMostFires * sizeof(gpu::Fire),
                                                VK_BUFFER_USAGE_STORAGE_BUFFER_BIT, true, "fires");
        sets_[slot] = ctx_.allocate(set_layout_);
        if (fires_[slot].mapped == nullptr || sets_[slot] == VK_NULL_HANDLE) {
            return;
        }
    }
    ok_ = true;
}

FirePass::~FirePass() {
    pipes_.destroy_all(ctx_.gpu());
    ctx_.gpu().destroy_later(noise_);
    for (Buffer& b : fires_) {
        ctx_.gpu().destroy_later(b);
    }
    const VkDevice d = ctx_.device();
    destroy_layout(d, layout_);
    destroy_layout(d, set_layout_);
    if (sampler_ != VK_NULL_HANDLE) {
        vkDestroySampler(d, sampler_, nullptr);
    }
}

bool FirePass::upload_noise() {
    Gpu& g = ctx_.gpu();
    const std::vector<std::uint8_t> bytes = fires::bake_noise();
    ImageDesc desc;
    desc.format = VK_FORMAT_R8_UNORM;
    desc.extent = {fires::kNoiseSize, fires::kNoiseSize, fires::kNoiseSize};
    desc.mips = fires::kNoiseMips;
    desc.type = VK_IMAGE_TYPE_3D;
    desc.view_type = VK_IMAGE_VIEW_TYPE_3D;
    desc.usage = VK_IMAGE_USAGE_SAMPLED_BIT | VK_IMAGE_USAGE_TRANSFER_DST_BIT;
    noise_ = g.create_image(desc, "smoke noise");
    Buffer staging = g.create_buffer(bytes.size(), VK_BUFFER_USAGE_TRANSFER_SRC_BIT, true,
                                     "smoke noise staging");
    if (noise_.image == VK_NULL_HANDLE || staging.mapped == nullptr) {
        g.destroy(staging);
        VIPER_LOG_ERROR("render", "fires: cannot create the smoke's noise");
        return false;
    }
    std::memcpy(staging.mapped, bytes.data(), bytes.size());
    g.submit_now([&](VkCommandBuffer cmd) {
        transition(cmd, noise_, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, VK_PIPELINE_STAGE_2_COPY_BIT,
                   VK_ACCESS_2_TRANSFER_WRITE_BIT);
        std::vector<VkBufferImageCopy> mips;
        VkDeviceSize offset = 0;
        for (std::uint32_t mip = 0; mip < desc.mips; ++mip) {
            const std::uint32_t size = fires::kNoiseSize >> mip;
            VkBufferImageCopy copy{};
            copy.bufferOffset = offset;
            copy.imageSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, mip, 0, 1};
            copy.imageExtent = {size, size, size};
            mips.push_back(copy);
            offset += VkDeviceSize{size} * size * size;
        }
        vkCmdCopyBufferToImage(cmd, staging.buffer, noise_.image,
                               VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL,
                               static_cast<std::uint32_t>(mips.size()), mips.data());
        transition(cmd, noise_, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL,
                   VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT, VK_ACCESS_2_SHADER_SAMPLED_READ_BIT);
    });
    g.destroy(staging);
    for (std::size_t slot = 0; slot < sets_.size(); ++slot) {
        DescriptorWriter()
            .image(0, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, noise_.view,
                   VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL, sampler_)
            .buffer(1, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, fires_[slot])
            .write(ctx_.device(), sets_[slot]);
    }
    return true;
}

bool FirePass::create_pipelines(const TargetFormat& format) {
    if (!ok_ || pipes_.contains(format)) {
        return ok_;
    }
    constexpr VkColorComponentFlags kRgb =
        VK_COLOR_COMPONENT_R_BIT | VK_COLOR_COMPONENT_G_BIT | VK_COLOR_COMPONENT_B_BIT;
    GraphicsPipelineDesc d;
    d.vertex = "fire.vert";
    d.fragment = "fire.frag";
    d.layout = layout_;
    d.depth_write = false;
    d.depth_format = format.depth;
    d.view_mask = format.view_mask();
    d.samples = format.samples;
    d.blend = GraphicsPipelineDesc::Blend::Premultiplied;
    // A headset's pixels are finer than smoke needs, and there are ten times as many.
    d.coarse = format.views > 1;
    Pipes p;
    d.color_formats = format.color_formats();
    d.write_masks = format.write_masks(false);
    d.write_masks[0] = kRgb;  // keep the HUD mask
    p.in_scene = create_graphics_pipeline(ctx_.gpu(), d);
    d.color_formats = {format.color};
    d.write_masks = {kRgb};
    p.over_scene = create_graphics_pipeline(ctx_.gpu(), d);
    pipes_.add(format, p);
    return p.in_scene != VK_NULL_HANDLE && p.over_scene != VK_NULL_HANDLE;
}

void FirePass::retain_pipelines(std::span<const TargetFormat> used) {
    pipes_.retain(ctx_.gpu(), used);
}

void FirePass::extract(const Scene& scene, std::span<const CullView> /*cull*/, std::uint32_t slot) {
    before_clouds_.clear();
    after_clouds_.clear();
    if (!ok_ || !scene.settings.fires_on || scene.fires.empty() || scene.views.empty()) {
        return;
    }
    // With the first fire: it takes some tenths of a second.
    if (noise_.image == VK_NULL_HANDLE && !upload_noise()) {
        ok_ = false;
        return;
    }
    constexpr double kNowhere = std::numeric_limits<double>::infinity();
    const auto clouds = [&](const sim::Vec3& at) {
        return sky_ != nullptr ? clouds_at(*sky_, places_, scene.cloud_drift, at)
                               : Clouds{kNowhere, kNowhere};
    };
    const sim::Vec3 eye = scene.views[0].eye;
    const double eye_height = sim::geo::to_geodetic(eye).height.si();
    const double over_eye = clouds(eye).begin;
    struct Seen {
        sim::Vec3 position;
        double distance;  // of the middle of the smoke
        bool after_clouds;
        gpu::Fire fire;
    };
    std::vector<Seen> seen;
    seen.reserve(scene.fires.size());
    for (const GroundFire& f : scene.fires) {
        const sim::geo::Geodetic geo = sim::geo::to_geodetic(f.position);
        const sim::geo::NedFrame ned = sim::geo::ned_frame(geo.latitude, geo.longitude);
        const sim::Vec3 up = -ned.down;
        const sim::Vec3 level = f.wind - up * sim::dot(f.wind, up);
        const double wind = sim::norm(level);
        const sim::Vec3 along = wind > 0.1 ? level * (1.0 / wind) : ned.east;
        const fires::Rise rise = fires::rise(f.width, wind);
        const Clouds over_fire = clouds(f.position);
        const sim::Vec3 middle =
            f.position + along * (0.25 * rise.bend * rise.top * rise.top) + up * (0.5 * rise.top);
        seen.push_back(
            {f.position, sim::norm(middle - eye), eye_height < std::min(over_eye, over_fire.begin),
             described(f, along, up, rise, over_fire.smoke_ends - geo.height.si(), scene.seconds)});
    }
    std::ranges::sort(seen, std::ranges::greater{}, &Seen::distance);
    const std::size_t left_out = seen.size() - std::min(seen.size(), kMostFires);
    auto* const to = static_cast<gpu::Fire*>(fires_[slot].mapped);
    for (std::size_t i = left_out; i < seen.size(); ++i) {
        const Seen& s = seen[i];
        to[i - left_out] = s.fire;
        (s.after_clouds ? after_clouds_ : before_clouds_)
            .push_back({s.position, static_cast<std::int32_t>(i - left_out)});
    }
}

void FirePass::scene_uses(std::vector<ImageUse>& images, std::vector<BufferAccess>& /*buffers*/) {
    if (!before_clouds_.empty()) {
        images.push_back({&noise_, Use::SampledGraphics});
    }
}

void FirePass::draw(PassContext& pass, VkDescriptorSet frame_set, std::uint32_t slot,
                    VkPipeline pipe, const sim::Vec3& ref_eye,
                    const std::vector<Item>& items) const {
    if (pipe == VK_NULL_HANDLE || items.empty()) {
        return;
    }
    vkCmdBindPipeline(pass.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, pipe);
    const VkDescriptorSet sets[] = {frame_set, sets_[slot]};
    vkCmdBindDescriptorSets(pass.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, layout_, 0, 2, sets, 0,
                            nullptr);
    for (const Item& item : items) {
        gpu::FirePush push{};
        push.origin = to_float4(item.position - ref_eye, 0.0F);
        push.fire = item.fire;
        vkCmdPushConstants(pass.cmd, layout_, VK_SHADER_STAGE_ALL, 0, sizeof(push), &push);
        vkCmdDraw(pass.cmd, 36, VIPER_FIRE_BOXES, 0, 0);
        ++pass.draws;
        pass.triangles += std::uint64_t{12} * VIPER_FIRE_BOXES;
    }
}

void FirePass::draw_blended(PassContext& pass, const ViewContext& view) const {
    const Pipes* pipes = pipes_.find(view.target.format);
    if (pipes != nullptr) {
        draw(pass, view.frame_set, view.slot, pipes->in_scene, view.ref_eye, before_clouds_);
    }
}

void FirePass::add_overlay_passes(OverlayContext& rc) {
    const Pipes* pipes = pipes_.find(rc.target.format);
    if (after_clouds_.empty() || pipes == nullptr || rc.cameras.empty()) {
        return;
    }
    ViewTarget& t = rc.target;
    Image* const color = t.multisampled() ? &t.msaa : &t.color;
    Image* const depth = &t.depth;
    // Set 0's maps of the clouds' shade are as the scene pass has left them: readable.
    std::vector<ImageUse> uses{
        {color, Use::ColorWrite}, {depth, Use::DepthTest}, {&noise_, Use::SampledGraphics}};
    std::vector<BufferAccess> buffers;
    atmosphere_.table_uses(uses, buffers);
    const std::string name =
        rc.name == "main" ? std::string{"fires"} : std::format("fires ({})", rc.name);
    rc.graph.add_pass(
        name, std::move(uses), std::move(buffers),
        [this, color, depth, pipe = pipes->over_scene, frame_set = rc.frame_set, slot = rc.slot,
         ref_eye = rc.cameras[0].eye, extent = t.extent, view_mask = t.format.view_mask(),
         rate = rc.edge_rate](PassContext& c) {
            VkRenderingAttachmentInfo over{};
            over.sType = VK_STRUCTURE_TYPE_RENDERING_ATTACHMENT_INFO;
            over.imageView = color->view;
            over.imageLayout = VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL;
            over.loadOp = VK_ATTACHMENT_LOAD_OP_LOAD;
            over.storeOp = VK_ATTACHMENT_STORE_OP_STORE;
            VkRenderingAttachmentInfo tested{};
            tested.sType = VK_STRUCTURE_TYPE_RENDERING_ATTACHMENT_INFO;
            tested.imageView = depth->view;
            tested.imageLayout = VK_IMAGE_LAYOUT_DEPTH_READ_ONLY_OPTIMAL;
            tested.loadOp = VK_ATTACHMENT_LOAD_OP_LOAD;
            tested.storeOp = VK_ATTACHMENT_STORE_OP_NONE;
            VkRenderingInfo ri{};
            ri.sType = VK_STRUCTURE_TYPE_RENDERING_INFO;
            ri.pNext = rate;
            ri.renderArea = {{0, 0}, extent};
            ri.layerCount = 1;
            ri.viewMask = view_mask;
            ri.colorAttachmentCount = 1;
            ri.pColorAttachments = &over;
            ri.pDepthAttachment = &tested;
            vkCmdBeginRendering(c.cmd, &ri);
            const VkViewport vp{
                0.0F, 0.0F, static_cast<float>(extent.width), static_cast<float>(extent.height),
                0.0F, 1.0F};
            const VkRect2D all{{0, 0}, extent};
            vkCmdSetViewport(c.cmd, 0, 1, &vp);
            vkCmdSetScissor(c.cmd, 0, 1, &all);
            draw(c, frame_set, slot, pipe, ref_eye, after_clouds_);
            vkCmdEndRendering(c.cmd);
        });
}

}  // namespace viper::render
