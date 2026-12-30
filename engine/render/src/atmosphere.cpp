#include "atmosphere.hpp"

#include "shader_types.hpp"

#include <algorithm>
#include <cmath>

namespace viper::render {

namespace {

constexpr VkExtent3D kTransmittanceSize{256, 64, 1};
constexpr VkExtent3D kMultiscatterSize{32, 32, 1};
// More rows than Hillaire's 192 x 108: the rows near the horizon carry the
// distant ground and haze at altitude, where too few showed as stripes.
constexpr VkExtent3D kSkyviewSize{512, 192, 1};
// Haze volume: azimuth from the sun, elevation, distance (AP_SLICES in
// common.glsl). One for all views: it is aligned with the sky, not a screen.
constexpr VkExtent3D kAerialSize{128, 64, 32};

// Set 1 bindings: storage views of the tables, for the compute passes.
constexpr std::uint32_t kTransmittance = 0;
constexpr std::uint32_t kMultiscatter = 1;
constexpr std::uint32_t kSkyview = 2;
constexpr std::uint32_t kAerial = 3;
constexpr std::uint32_t kIrradiance = 4;

// The vectors of a gpu::AirPlace.
constexpr std::uint32_t kAirLayers = 3;
static_assert(sizeof(gpu::AirPlace) == kAirLayers * sizeof(gpu::vec4));

std::uint32_t groups(std::uint32_t n, std::uint32_t size) {
    return (n + size - 1) / size;
}

}  // namespace

Atmosphere::Atmosphere(RenderContext& ctx) : ctx_(ctx) {
    Gpu& g = ctx_.gpu();
    ImageDesc lut;
    lut.format = VK_FORMAT_R16G16B16A16_SFLOAT;
    lut.usage = VK_IMAGE_USAGE_SAMPLED_BIT | VK_IMAGE_USAGE_STORAGE_BIT;
    lut.extent = kTransmittanceSize;
    transmittance_ = g.create_image(lut, "transmittance");
    lut.extent = kMultiscatterSize;
    multiscatter_ = g.create_image(lut, "multiple scattering");
    lut.extent = kSkyviewSize;
    skyview_ = g.create_image(lut, "sky view");
    lut.extent = kAerialSize;
    lut.type = VK_IMAGE_TYPE_3D;
    lut.view_type = VK_IMAGE_VIEW_TYPE_3D;
    aerial_ = g.create_image(lut, "aerial perspective");
    irradiance_ =
        g.create_buffer(VkDeviceSize{9} * 16,
                        VK_BUFFER_USAGE_STORAGE_BUFFER_BIT | VK_BUFFER_USAGE_UNIFORM_BUFFER_BIT,
                        false, "sky irradiance");
    ImageDesc air;
    air.format = VK_FORMAT_R32G32B32A32_SFLOAT;
    air.extent = {VIPER_PLACES, VIPER_PLACES, 1};
    air.layers = kAirLayers;
    air.view_type = VK_IMAGE_VIEW_TYPE_2D_ARRAY;
    air.usage = VK_IMAGE_USAGE_SAMPLED_BIT | VK_IMAGE_USAGE_TRANSFER_DST_BIT;
    air_places_ = g.create_image(air, "air by place");
    for (Buffer& b : air_staging_) {
        b = g.create_buffer(VkDeviceSize{VIPER_PLACES} * VIPER_PLACES * sizeof(gpu::AirPlace),
                            VK_BUFFER_USAGE_TRANSFER_SRC_BIT, true, "air by place");
        if (b.mapped == nullptr || air_places_.image == VK_NULL_HANDLE) {
            return;
        }
    }
    VkSamplerCreateInfo repeats{};
    repeats.sType = VK_STRUCTURE_TYPE_SAMPLER_CREATE_INFO;
    repeats.magFilter = VK_FILTER_LINEAR;
    repeats.minFilter = VK_FILTER_LINEAR;
    if (!vk_ok(vkCreateSampler(ctx_.device(), &repeats, nullptr, &repeating_), "vkCreateSampler")) {
        return;
    }
    // Bound from the first frame on, whether there is anything in it or not.
    g.submit_now([&](VkCommandBuffer cmd) {
        transition(cmd, air_places_, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL,
                   VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT, VK_ACCESS_2_SHADER_SAMPLED_READ_BIT);
    });

    const BindingDesc bindings[] = {
        {kTransmittance, VK_DESCRIPTOR_TYPE_STORAGE_IMAGE, VK_SHADER_STAGE_COMPUTE_BIT},
        {kMultiscatter, VK_DESCRIPTOR_TYPE_STORAGE_IMAGE, VK_SHADER_STAGE_COMPUTE_BIT},
        {kSkyview, VK_DESCRIPTOR_TYPE_STORAGE_IMAGE, VK_SHADER_STAGE_COMPUTE_BIT},
        {kAerial, VK_DESCRIPTOR_TYPE_STORAGE_IMAGE, VK_SHADER_STAGE_COMPUTE_BIT},
        {kIrradiance, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, VK_SHADER_STAGE_COMPUTE_BIT},
    };
    set_layout_ = create_set_layout(g, bindings);
    layout_ = ctx_.pipeline_layout(set_layout_);
    set_ = ctx_.allocate(set_layout_);
    if (set_ == VK_NULL_HANDLE || aerial_.image == VK_NULL_HANDLE ||
        skyview_.image == VK_NULL_HANDLE || multiscatter_.image == VK_NULL_HANDLE ||
        transmittance_.image == VK_NULL_HANDLE || irradiance_.buffer == VK_NULL_HANDLE) {
        return;
    }
    DescriptorWriter()
        .image(kTransmittance, VK_DESCRIPTOR_TYPE_STORAGE_IMAGE, transmittance_.view,
               VK_IMAGE_LAYOUT_GENERAL)
        .image(kMultiscatter, VK_DESCRIPTOR_TYPE_STORAGE_IMAGE, multiscatter_.view,
               VK_IMAGE_LAYOUT_GENERAL)
        .image(kSkyview, VK_DESCRIPTOR_TYPE_STORAGE_IMAGE, skyview_.view, VK_IMAGE_LAYOUT_GENERAL)
        .image(kAerial, VK_DESCRIPTOR_TYPE_STORAGE_IMAGE, aerial_.view, VK_IMAGE_LAYOUT_GENERAL)
        .buffer(kIrradiance, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, irradiance_)
        .write(ctx_.device(), set_);

    transmittance_pipe_ = create_compute_pipeline(g, "atmo_transmittance.comp", layout_);
    multiscatter_pipe_ = create_compute_pipeline(g, "atmo_multiscatter.comp", layout_);
    skyview_pipe_ = create_compute_pipeline(g, "atmo_skyview.comp", layout_);
    aerial_pipe_ = create_compute_pipeline(g, "atmo_aerial.comp", layout_);
    irradiance_pipe_ = create_compute_pipeline(g, "atmo_irradiance.comp", layout_);
    ok_ = transmittance_pipe_ != VK_NULL_HANDLE && multiscatter_pipe_ != VK_NULL_HANDLE &&
          skyview_pipe_ != VK_NULL_HANDLE && aerial_pipe_ != VK_NULL_HANDLE &&
          irradiance_pipe_ != VK_NULL_HANDLE;
}

Atmosphere::~Atmosphere() {
    const VkDevice d = ctx_.device();
    pipes_.destroy_all(ctx_.gpu());
    for (VkPipeline* p : {&transmittance_pipe_, &multiscatter_pipe_, &skyview_pipe_, &aerial_pipe_,
                          &irradiance_pipe_}) {
        destroy_pipeline(d, *p);
    }
    destroy_layout(d, layout_);
    destroy_layout(d, set_layout_);
    for (Image* i : {&transmittance_, &multiscatter_, &skyview_, &aerial_}) {
        ctx_.gpu().destroy(*i);
    }
    ctx_.gpu().destroy(irradiance_);
    ctx_.gpu().destroy(air_places_);
    for (Buffer& b : air_staging_) {
        ctx_.gpu().destroy(b);
    }
    if (repeating_ != VK_NULL_HANDLE) {
        vkDestroySampler(d, repeating_, nullptr);
    }
}

void Atmosphere::set_air_places(std::span<const gpu::AirPlace> places, std::uint32_t slot) {
    // Layer by layer, as the image takes them.
    auto* const to = static_cast<gpu::vec4*>(air_staging_[slot].mapped);
    for (std::size_t i = 0; i < places.size(); ++i) {
        to[i] = places[i].shade;
        to[places.size() + i] = places[i].mist;
        to[2 * places.size() + i] = places[i].taken;
    }
    new_air_ = slot;
}

void Atmosphere::extract(const Scene& scene, std::span<const CullView> /*cull*/,
                         std::uint32_t /*slot*/) {
    mie_ = scene.settings.mie;
}

void Atmosphere::prepare(PrepareContext& ctx) {
    RenderGraph& graph = ctx.graph;
    const VkDescriptorSet frame_set = ctx.frame_set;
    const double mie = mie_;
    const VkPipelineLayout layout = layout_;
    const VkDescriptorSet sets[] = {frame_set, set_};
    const auto dispatch = [layout, sets](PassContext& c, VkPipeline pipe, std::uint32_t gx,
                                         std::uint32_t gy) {
        vkCmdBindPipeline(c.cmd, VK_PIPELINE_BIND_POINT_COMPUTE, pipe);
        vkCmdBindDescriptorSets(c.cmd, VK_PIPELINE_BIND_POINT_COMPUTE, layout, 0, 2, sets, 0,
                                nullptr);
        vkCmdDispatch(c.cmd, gx, gy, 1);
        c.dispatch_groups += std::uint64_t{gx} * gy;
    };
    if (new_air_) {
        graph.add_pass("air by place", {{&air_places_, Use::TransferDst}},
                       [this, slot = *new_air_](PassContext& c) {
                           VkBufferImageCopy copy{};
                           copy.imageSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 0, kAirLayers};
                           copy.imageExtent = {VIPER_PLACES, VIPER_PLACES, 1};
                           vkCmdCopyBufferToImage(c.cmd, air_staging_[slot].buffer,
                                                  air_places_.image,
                                                  VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, 1, &copy);
                       });
        new_air_.reset();
    }
    if (tables_mie_ != mie || tables_mist_ != mist_) {
        tables_mie_ = mie;
        tables_mist_ = mist_;
        graph.add_pass("transmittance", {{&transmittance_, Use::StorageWrite}},
                       [this, dispatch](PassContext& c) {
                           dispatch(c, transmittance_pipe_, groups(kTransmittanceSize.width, 8),
                                    groups(kTransmittanceSize.height, 8));
                       });
        graph.add_pass(
            "multiple scattering",
            {{&transmittance_, Use::SampledCompute}, {&multiscatter_, Use::StorageWrite}},
            [this, dispatch](PassContext& c) {
                dispatch(c, multiscatter_pipe_, groups(kMultiscatterSize.width, 8),
                         groups(kMultiscatterSize.height, 8));
            });
    }
    graph.add_pass("sky view",
                   {{&transmittance_, Use::SampledCompute},
                    {&multiscatter_, Use::SampledCompute},
                    {&air_places_, Use::SampledCompute},
                    {&skyview_, Use::StorageWrite}},
                   [this, dispatch](PassContext& c) {
                       dispatch(c, skyview_pipe_, groups(kSkyviewSize.width, 8),
                                groups(kSkyviewSize.height, 8));
                   });
    // The coefficients are read by the scene's shaders (scene_buffers()).
    graph.add_pass("sky irradiance", {{&skyview_, Use::SampledCompute}},
                   {{&irradiance_, BufferUse::StorageWriteCompute}},
                   [this, dispatch](PassContext& c) { dispatch(c, irradiance_pipe_, 1, 1); });
    graph.add_pass("aerial perspective",
                   {{&transmittance_, Use::SampledCompute},
                    {&multiscatter_, Use::SampledCompute},
                    {&air_places_, Use::SampledCompute},
                    {&aerial_, Use::StorageWrite}},
                   [this, dispatch](PassContext& c) {
                       dispatch(c, aerial_pipe_, groups(kAerialSize.width, 8),
                                groups(kAerialSize.height, 8));
                   });
}

double Atmosphere::aerial_range_km(double eye_height_m) {
    // Distance to the horizon from the eye plus from a 4.5 km summit beyond
    // it: everything the eye can see of the ground lies inside the volume.
    const auto horizon = [](double h_km) {
        return std::sqrt(std::max(h_km, 0.0) * (2.0 * kBottomRadiusKm + std::max(h_km, 0.0)));
    };
    return std::clamp(horizon(eye_height_m * 1e-3) + horizon(4.5), 150.0, 1200.0);
}

void Atmosphere::table_uses(std::vector<ImageUse>& images, std::vector<BufferAccess>& buffers) {
    images.push_back({&transmittance_, Use::SampledGraphics});
    images.push_back({&multiscatter_, Use::SampledGraphics});
    images.push_back({&skyview_, Use::SampledGraphics});
    images.push_back({&aerial_, Use::SampledGraphics});
    buffers.push_back({&irradiance_, BufferUse::Uniform});
}

bool Atmosphere::create_pipelines(const TargetFormat& format) {
    if (pipes_.contains(format)) {
        return true;
    }
    GraphicsPipelineDesc sky;
    sky.vertex = "fullscreen.vert";
    sky.fragment = "sky.frag";
    sky.layout = layout_;
    sky.cull = VK_CULL_MODE_NONE;
    sky.depth_write = false;
    sky.depth_compare = VK_COMPARE_OP_GREATER_OR_EQUAL;  // only where depth is still cleared
    sky.color_formats = format.color_formats();
    sky.write_masks = format.write_masks(false);
    sky.depth_format = format.depth;
    sky.view_mask = format.view_mask();
    sky.samples = format.samples;
    const Pipes p{create_graphics_pipeline(ctx_.gpu(), sky)};
    pipes_.add(format, p);
    return p.sky != VK_NULL_HANDLE;
}

void Atmosphere::retain_pipelines(std::span<const TargetFormat> used) {
    pipes_.retain(ctx_.gpu(), used);
}

void Atmosphere::draw_scene(PassContext& pass, const ViewContext& view) const {
    const Pipes* p = pipes_.find(view.target.format);
    if (p == nullptr) {
        return;
    }
    PassContext& ctx = pass;
    vkCmdBindPipeline(ctx.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, p->sky);
    vkCmdBindDescriptorSets(ctx.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, layout_, 0, 1,
                            &view.frame_set, 0, nullptr);
    vkCmdDraw(ctx.cmd, 3, 1, 0, 0);
    ++ctx.draws;
    ctx.triangles += 1;
}

}  // namespace viper::render
