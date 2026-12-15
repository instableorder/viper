// The renderer's frame loop and scene orchestration. What each part draws
// lives in its own module (atmosphere, terrain_pass, hud_pass, cockpit_pass,
// tonemap_pass, screenshot, ui_layer); this file owns the frames in flight,
// the frame uniforms and the scene target, and puts the passes in order.
#include "atmosphere.hpp"
#include "cockpit_pass.hpp"
#include "context.hpp"
#include "exposure.hpp"
#include "frame_uniforms.hpp"
#include "hud_pass.hpp"
#include "resolve_pass.hpp"
#include "screenshot.hpp"
#include "terrain_pass.hpp"
#include "tonemap_pass.hpp"
#include "ui_layer.hpp"
#include "view_target.hpp"

#include <viper/core/log.hpp>
#include <viper/core/profile.hpp>
#include <viper/platform/platform.hpp>
#include <viper/render/renderer.hpp>
#include <viper/sim/geo.hpp>

#include <algorithm>
#include <cmath>
#include <cstring>
#include <optional>

namespace viper::render {

namespace {

constexpr double kSunAngularRadius = 0.2666 * 3.14159265358979323846 / 180.0;
constexpr double kD2R = 3.14159265358979323846 / 180.0;
// Solar illuminance at the top of the atmosphere, lux (the solar constant,
// about 1361 W/m2, times the sun's luminous efficacy of about 94 lm/W; the
// atmosphere tables then take away what the air scatters and absorbs).
constexpr float kSunIlluminance = 128000.0F;

void viewport_scissor(VkCommandBuffer cmd, VkExtent2D e) {
    const VkViewport vp{0.0F, 0.0F, static_cast<float>(e.width), static_cast<float>(e.height),
                        0.0F, 1.0F};
    const VkRect2D sc{{0, 0}, e};
    vkCmdSetViewport(cmd, 0, 1, &vp);
    vkCmdSetScissor(cmd, 0, 1, &sc);
}

// Scene target size for an output size and render scale.
VkExtent2D scaled(VkExtent2D out, double scale) {
    const double s = std::clamp(scale, 0.25, 2.0);
    return {std::max(1U, static_cast<std::uint32_t>(std::lround(out.width * s))),
            std::max(1U, static_cast<std::uint32_t>(std::lround(out.height * s)))};
}

}  // namespace

// Declared in order of construction; destroyed in reverse, the context last.
struct Renderer::Modules {
    explicit Modules(Gpu& gpu)
        : ctx(gpu),
          atmosphere(ctx),
          exposure(ctx),
          hud(ctx),
          cockpit(ctx),
          resolve(ctx),
          tonemap(ctx),
          screenshot(gpu) {}

    RenderContext ctx;
    Atmosphere atmosphere;
    AutoExposure exposure;
    HudPass hud;
    CockpitPass cockpit;
    ResolvePass resolve;
    TonemapPass tonemap;
    Screenshot screenshot;
    std::unique_ptr<TerrainPass> terrain;  // null without a theatre
    std::unique_ptr<UiLayer> ui;
    ViewTarget target;
    std::optional<TargetFormat> pipelines;  // what the scene pipelines were built for
};

Renderer::Renderer(platform::Window& window, platform::VulkanDevice& device,
                   const RendererOptions& options)
    : window_(window), dev_(device), options_(options), swapchain_(device) {
    gpu_ = std::make_unique<Gpu>(device);
    graph_ = std::make_unique<RenderGraph>(*gpu_);
    std::uint32_t w = 0;
    std::uint32_t h = 0;
    window_.pixel_size(w, h);
    if (!swapchain_.create(w == 0 ? 1 : w, h == 0 ? 1 : h)) {
        return;
    }
    m_ = std::make_unique<Modules>(*gpu_);
    if (!m_->ctx.ok() || !m_->atmosphere.ok() || !m_->exposure.ok() || !m_->hud.ok() ||
        !m_->cockpit.ok() || !m_->resolve.ok() || !m_->tonemap.ok()) {
        VIPER_LOG_ERROR("render", "cannot create the renderer's GPU resources");
        return;
    }
    if (!options_.theatre.empty()) {
        TerrainOptions to = options_.terrain;
        to.theatre = options_.theatre;
        m_->terrain = std::make_unique<TerrainPass>(m_->ctx, to);
        if (!m_->terrain->ok()) {
            m_->terrain.reset();
        }
    }
    if (!m_->terrain) {
        VIPER_LOG_WARN("render", "no terrain: {}",
                       options_.theatre.empty() ? "no theatre given" : "theatre failed to load");
    }
    if (!create_frames()) {
        return;
    }
    m_->tonemap.create_pipelines(swapchain_.format());
    m_->hud.create_pipelines(swapchain_.format());
    m_->ui = std::make_unique<UiLayer>(window_, dev_, swapchain_);
    if (!m_->ui->ok()) {
        return;
    }
    ok_ = true;
    VIPER_LOG_INFO("render",
                   "renderer ready: {} frames in flight, render graph, reverse-Z, "
                   "{:.0f} MB GPU memory",
                   kFramesInFlight, static_cast<double>(gpu_->allocated_bytes()) / 1048576.0);
}

bool Renderer::create_frames() {
    const VkDevice d = dev_.device();
    frames_.resize(kFramesInFlight);
    for (Frame& f : frames_) {
        VkCommandPoolCreateInfo pci{};
        pci.sType = VK_STRUCTURE_TYPE_COMMAND_POOL_CREATE_INFO;
        pci.flags = VK_COMMAND_POOL_CREATE_TRANSIENT_BIT;
        pci.queueFamilyIndex = dev_.queue_family();
        if (!vk_ok(vkCreateCommandPool(d, &pci, nullptr, &f.pool), "vkCreateCommandPool")) {
            return false;
        }
        VkCommandBufferAllocateInfo cai{};
        cai.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO;
        cai.commandPool = f.pool;
        cai.level = VK_COMMAND_BUFFER_LEVEL_PRIMARY;
        cai.commandBufferCount = 1;
        VkFenceCreateInfo fci{};
        fci.sType = VK_STRUCTURE_TYPE_FENCE_CREATE_INFO;
        fci.flags = VK_FENCE_CREATE_SIGNALED_BIT;
        VkSemaphoreCreateInfo sci{};
        sci.sType = VK_STRUCTURE_TYPE_SEMAPHORE_CREATE_INFO;
        if (!vk_ok(vkAllocateCommandBuffers(d, &cai, &f.cmd), "vkAllocateCommandBuffers") ||
            !vk_ok(vkCreateFence(d, &fci, nullptr, &f.in_flight), "vkCreateFence") ||
            !vk_ok(vkCreateSemaphore(d, &sci, nullptr, &f.image_acquired), "vkCreateSemaphore")) {
            return false;
        }
        f.uniforms = gpu_->create_buffer(sizeof(FrameUniforms), VK_BUFFER_USAGE_UNIFORM_BUFFER_BIT,
                                         true, "frame uniforms");
        f.set = m_->ctx.allocate(m_->ctx.frame_layout());
        if (f.uniforms.buffer == VK_NULL_HANDLE || f.set == VK_NULL_HANDLE) {
            return false;
        }
        const Atmosphere& a = m_->atmosphere;
        const VkSampler s = m_->ctx.linear_clamp();
        constexpr VkImageLayout kRead = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
        constexpr VkDescriptorType kSampled = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
        DescriptorWriter()
            .buffer(kFrameUniforms, VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER, f.uniforms)
            .image(kTransmittanceLut, kSampled, a.transmittance().view, kRead, s)
            .image(kMultiscatterLut, kSampled, a.multiscatter().view, kRead, s)
            .image(kSkyviewLut, kSampled, a.skyview().view, kRead, s)
            .image(kAerialLut, kSampled, a.aerial().view, kRead, s)
            .buffer(kExposureBuffer, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, m_->exposure.buffer())
            .buffer(kSkyIrradianceBuffer, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, a.sky_irradiance())
            .write(d, f.set);
    }
    return true;
}

Renderer::~Renderer() {
    if (dev_.device() == VK_NULL_HANDLE) {
        return;
    }
    vkDeviceWaitIdle(dev_.device());
    const VkDevice d = dev_.device();
    if (m_) {
        m_->ui.reset();  // ImGui first: it holds swapchain-format pipelines
        destroy_view_target(*gpu_, m_->target);
        for (Frame& f : frames_) {
            gpu_->destroy(f.uniforms);
        }
        m_.reset();
    }
    for (Frame& f : frames_) {
        if (f.image_acquired != VK_NULL_HANDLE) {
            vkDestroySemaphore(d, f.image_acquired, nullptr);
        }
        if (f.in_flight != VK_NULL_HANDLE) {
            vkDestroyFence(d, f.in_flight, nullptr);
        }
        if (f.pool != VK_NULL_HANDLE) {
            vkDestroyCommandPool(d, f.pool, nullptr);
        }
    }
    graph_.reset();
    swapchain_.destroy();
}

bool Renderer::handle_event(const SDL_Event& event) {
    return ok_ && m_->ui->handle_event(event);
}

void Renderer::request_screenshot(const std::filesystem::path& png) {
    if (m_) {
        m_->screenshot.request(png);
    }
}

bool Renderer::screenshot_pending() const noexcept {
    return m_ && m_->screenshot.pending();
}

bool Renderer::rebuild_swapchain() {
    std::uint32_t w = 0;
    std::uint32_t h = 0;
    window_.pixel_size(w, h);
    if (w == 0 || h == 0) {
        return false;  // minimised: try again next frame
    }
    if (!swapchain_.create(w, h)) {
        return false;
    }
    m_->ui->swapchain_rebuilt(swapchain_);
    m_->tonemap.create_pipelines(swapchain_.format());
    m_->hud.create_pipelines(swapchain_.format());
    resize_pending_ = false;
    ++rebuilds_;
    VIPER_LOG_DEBUG("render", "swapchain rebuilt: {}x{}", w, h);
    return true;
}

bool Renderer::begin_frame() {
    VIPER_PROFILE_ZONE("render.begin_frame");
    if (!ok_) {
        return false;
    }
    if (resize_pending_ || swapchain_.handle() == VK_NULL_HANDLE) {
        if (!rebuild_swapchain()) {
            return false;
        }
    }
    Frame& f = frames_[frame_index_];
    const VkDevice d = dev_.device();
    vkWaitForFences(d, 1, &f.in_flight, VK_TRUE, UINT64_MAX);
    m_->screenshot.finish(frame_index_);

    const VkResult acquired = vkAcquireNextImageKHR(
        d, swapchain_.handle(), UINT64_MAX, f.image_acquired, VK_NULL_HANDLE, &image_index_);
    if (acquired == VK_ERROR_OUT_OF_DATE_KHR) {
        resize_pending_ = true;
        return false;
    }
    if (acquired == VK_SUBOPTIMAL_KHR) {
        resize_pending_ = true;  // draw this one, rebuild after present
    } else if (acquired != VK_SUCCESS) {
        VIPER_LOG_ERROR("render", "vkAcquireNextImageKHR: {}", platform::vk_result_name(acquired));
        return false;
    }
    vkResetFences(d, 1, &f.in_flight);
    graph_->begin(frame_index_);
    m_->ui->new_frame();
    frame_started_ = true;
    return true;
}

void Renderer::record_scene(const Scene& scene, Image& swap) {
    Modules& m = *m_;
    Frame& f = frames_[frame_index_];
    const VkDescriptorSet set = f.set;
    const RenderSettings& rs = scene.settings;

    // --- scene target and pipelines ------------------------------------------------------
    TargetFormat format;
    format.views =
        static_cast<std::uint32_t>(std::clamp<std::size_t>(scene.views.size(), 1, kMaxViews));
    format.samples = supported_samples(*gpu_, rs.msaa);
    const VkExtent2D ext = scaled(swapchain_.extent(), rs.render_scale);
    if (!m.target.valid() || m.target.extent.width != ext.width ||
        m.target.extent.height != ext.height || !(m.target.format == format)) {
        destroy_view_target(*gpu_, m.target);  // waits for the GPU
        m.target = create_view_target(*gpu_, ext, format);
        m.tonemap.set_source(m.target);
        m.resolve.set_source(m.target);
        m.exposure.set_source(m.target);
        m.hud.set_source(m.target);
    }
    if (!m.target.valid()) {
        return;
    }
    if (!m.pipelines || !(*m.pipelines == format)) {
        vkDeviceWaitIdle(dev_.device());
        m.atmosphere.create_pipelines(format);
        m.cockpit.create_pipelines(format);
        m.resolve.create_pipelines(format);
        if (m.terrain) {
            m.terrain->create_pipelines(format);
        }
        m.pipelines = format;
    }
    const std::uint32_t views = format.views;

    // --- uniforms ----------------------------------------------------------------------
    FrameUniforms u{};
    const sim::Vec3 ref = scene.views[0].eye;
    std::vector<CullView> cull;
    for (std::uint32_t i = 0; i < views; ++i) {
        const SceneView& v = scene.views[i];
        const sim::Vec3 offset = v.ecef_to_cam * (ref - v.eye);
        const float4x4 view = to_float4x4(v.ecef_to_cam, to_float(offset));
        u.views[i].view_proj = reverse_z_infinite(v.fov, rs.near_plane) * view;
        u.views[i].cam_to_ecef = to_float4x4(v.ecef_to_cam.transposed());
        u.views[i].fov = {static_cast<float>(v.fov.left), static_cast<float>(v.fov.right),
                          static_cast<float>(v.fov.up), static_cast<float>(v.fov.down)};
        const sim::geo::Geodetic geo = sim::geo::to_geodetic(v.eye);
        const sim::geo::NedFrame ned = sim::geo::ned_frame(geo.latitude, geo.longitude);
        u.views[i].eye_up = to_float4(-ned.down, static_cast<float>(geo.height.si()));
        u.views[i].viewport = {static_cast<float>(ext.width), static_cast<float>(ext.height),
                               1.0F / static_cast<float>(ext.width),
                               1.0F / static_cast<float>(ext.height)};
        cull.push_back({v.eye, v.ecef_to_cam, v.fov,
                        static_cast<double>(ext.height) / (v.fov.up + v.fov.down)});
    }
    u.cockpit = to_float4x4(scene.body_to_ecef, to_float(scene.design_eye - ref));
    u.body_to_ecef = to_float4x4(scene.body_to_ecef);
    u.sun_dir =
        to_float4(sim::normalized(scene.sun_dir), static_cast<float>(std::cos(kSunAngularRadius)));
    u.sun_illum = {kSunIlluminance, kSunIlluminance, kSunIlluminance, 0.0F};
    const double eye_h = std::max(sim::geo::to_geodetic(ref).height.si(), 1.0);
    u.atmo = {static_cast<float>(Atmosphere::kBottomRadiusKm),
              static_cast<float>(Atmosphere::kTopRadiusKm),
              static_cast<float>(Atmosphere::kBottomRadiusKm + eye_h * 1e-3),
              static_cast<float>(Atmosphere::kAerialRangeKm)};
    u.hud_rect = {static_cast<float>(scene.hud_field[0] * kD2R),
                  static_cast<float>(scene.hud_field[1] * kD2R),
                  static_cast<float>(scene.hud_field[2] * kD2R),
                  static_cast<float>(scene.hud_field[3] * kD2R)};
    // HUD green, written as an already exposed value so its brightness does
    // not follow the scene's (the pilot sets it with the brightness knob).
    const auto hud_k = static_cast<float>(rs.hud_brightness);
    u.hud_color = {0.25F * hud_k, 1.6F * hud_k, 0.45F * hud_k,
                   std::max(0.8F, static_cast<float>(swapchain_.extent().height) / 1080.0F)};
    u.params = {0.0F, static_cast<float>(views), static_cast<float>(rs.relief),
                static_cast<float>(rs.mie)};
    u.ground_albedo = {0.35F, 0.30F, 0.24F, 0.0F};
    std::memcpy(f.uniforms.mapped, &u, sizeof(u));

    m.hud.update(frame_index_, scene.hud);
    if (m.terrain) {
        m.terrain->update(cull);
        m.terrain->set_sun(scene.sun_dir);
    }

    // --- passes --------------------------------------------------------------------------
    if (m.terrain) {
        m.terrain->add_upload_pass(*graph_, frame_index_);
    }
    m.atmosphere.add_passes(*graph_, set, views, rs.mie);

    std::vector<ImageUse> uses = m.atmosphere.scene_uses();
    uses.push_back({&m.target.color, Use::ColorWrite});  // drawn, or resolved into
    uses.push_back({&m.target.depth, Use::DepthWrite});
    const bool msaa = m.target.multisampled();
    if (msaa) {
        uses.pop_back();
        uses.pop_back();
        uses.push_back({&m.target.msaa, Use::ColorWrite});
        uses.push_back({&m.target.depth, Use::DepthWrite});
    }
    const bool draw_cockpit = scene.cockpit;
    graph_->add_pass(
        "scene", std::move(uses), [&m, set, ext, ref, draw_cockpit, msaa](PassContext& c) {
            // With MSAA the scene goes into the multisampled image; the
            // resolve pass averages it into the target's colour after.
            VkRenderingAttachmentInfo color{};
            color.sType = VK_STRUCTURE_TYPE_RENDERING_ATTACHMENT_INFO;
            color.imageView = msaa ? m.target.msaa.view : m.target.color.view;
            color.imageLayout = VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL;
            color.loadOp = VK_ATTACHMENT_LOAD_OP_CLEAR;
            color.storeOp = VK_ATTACHMENT_STORE_OP_STORE;
            VkRenderingAttachmentInfo depth{};
            depth.sType = VK_STRUCTURE_TYPE_RENDERING_ATTACHMENT_INFO;
            depth.imageView = m.target.depth.view;
            depth.imageLayout = VK_IMAGE_LAYOUT_DEPTH_ATTACHMENT_OPTIMAL;
            depth.loadOp = VK_ATTACHMENT_LOAD_OP_CLEAR;
            depth.storeOp = VK_ATTACHMENT_STORE_OP_DONT_CARE;
            depth.clearValue.depthStencil = {0.0F, 0};  // reverse-Z: 0 is infinitely far
            VkRenderingInfo ri{};
            ri.sType = VK_STRUCTURE_TYPE_RENDERING_INFO;
            ri.renderArea = {{0, 0}, ext};
            ri.layerCount = 1;
            ri.viewMask = m.target.format.view_mask();
            ri.colorAttachmentCount = 1;
            ri.pColorAttachments = &color;
            ri.pDepthAttachment = &depth;
            vkCmdBeginRendering(c.cmd, &ri);
            viewport_scissor(c.cmd, ext);
            if (m.terrain) {
                m.terrain->draw(c, set, ref);
            }
            m.atmosphere.draw_sky(c, set);  // where the terrain left depth cleared
            if (draw_cockpit) {
                // The combiner glass last: where it is seen, it marks the
                // scene target's alpha for the HUD pass.
                m.cockpit.draw_opaque(c, set);
                m.cockpit.draw_glass(c, set);
            }
            vkCmdEndRendering(c.cmd);
        });

    if (msaa) {
        m.resolve.add_pass(*graph_, set, m.target);
    }
    m.tonemap.add_pass(*graph_, set, m.target, 0, swap, swapchain_.extent());
    m.hud.add_pass(*graph_, set, frame_index_, m.target, 0, swap, swapchain_.extent());
    // Meter this frame for the next one.
    const std::uint64_t now = platform::monotonic_ns();
    ExposureControl ec;
    ec.dt = last_frame_ns_ != 0 ? static_cast<double>(now - last_frame_ns_) * 1e-9 : 1.0 / 60.0;
    ec.fixed_ev100 = rs.fixed_ev100;
    ec.compensation = rs.exposure_compensation;
    last_frame_ns_ = now;
    m.exposure.add_pass(*graph_, set, m.target, ec);
}

void Renderer::end_frame(const Scene* scene, const std::array<float, 4>& clear_rgba) {
    VIPER_PROFILE_ZONE("render.end_frame");
    if (!frame_started_) {
        return;
    }
    frame_started_ = false;

    Frame& f = frames_[frame_index_];
    vkResetCommandPool(dev_.device(), f.pool, 0);
    VkCommandBufferBeginInfo bi{};
    bi.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO;
    bi.flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT;
    vkBeginCommandBuffer(f.cmd, &bi);

    Image swap;
    swap.image = swapchain_.image(image_index_);
    swap.view = swapchain_.view(image_index_);
    swap.format = swapchain_.format();
    swap.extent = {swapchain_.extent().width, swapchain_.extent().height, 1};
    swap.owned = false;
    const VkExtent2D ext = swapchain_.extent();

    if (scene != nullptr && !scene->views.empty()) {
        record_scene(*scene, swap);
    } else {
        graph_->add_pass("clear", {{&swap, Use::ColorWrite}}, [&](PassContext& c) {
            VkRenderingAttachmentInfo color{};
            color.sType = VK_STRUCTURE_TYPE_RENDERING_ATTACHMENT_INFO;
            color.imageView = swap.view;
            color.imageLayout = VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL;
            color.loadOp = VK_ATTACHMENT_LOAD_OP_CLEAR;
            color.storeOp = VK_ATTACHMENT_STORE_OP_STORE;
            color.clearValue.color = {{clear_rgba[0], clear_rgba[1], clear_rgba[2], clear_rgba[3]}};
            VkRenderingInfo ri{};
            ri.sType = VK_STRUCTURE_TYPE_RENDERING_INFO;
            ri.renderArea = {{0, 0}, ext};
            ri.layerCount = 1;
            ri.colorAttachmentCount = 1;
            ri.pColorAttachments = &color;
            vkCmdBeginRendering(c.cmd, &ri);
            vkCmdEndRendering(c.cmd);
        });
    }

    // The screenshot is taken before the UI goes on top.
    m_->screenshot.add_pass(*graph_, swap, ext, swapchain_.transfer_src(), frame_index_);
    m_->ui->add_pass(*graph_, swap, ext);
    graph_->add_pass("present", {{&swap, Use::Present}}, {});
    graph_->execute(f.cmd);
    vkEndCommandBuffer(f.cmd);

    VkSemaphoreSubmitInfo wait{};
    wait.sType = VK_STRUCTURE_TYPE_SEMAPHORE_SUBMIT_INFO;
    wait.semaphore = f.image_acquired;
    wait.stageMask = VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT;
    VkSemaphoreSubmitInfo signal{};
    signal.sType = VK_STRUCTURE_TYPE_SEMAPHORE_SUBMIT_INFO;
    signal.semaphore = swapchain_.render_done(image_index_);
    signal.stageMask = VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT;
    VkCommandBufferSubmitInfo cbi{};
    cbi.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_SUBMIT_INFO;
    cbi.commandBuffer = f.cmd;
    VkSubmitInfo2 si{};
    si.sType = VK_STRUCTURE_TYPE_SUBMIT_INFO_2;
    si.waitSemaphoreInfoCount = 1;
    si.pWaitSemaphoreInfos = &wait;
    si.commandBufferInfoCount = 1;
    si.pCommandBufferInfos = &cbi;
    si.signalSemaphoreInfoCount = 1;
    si.pSignalSemaphoreInfos = &signal;
    vk_ok(vkQueueSubmit2(dev_.queue(), 1, &si, f.in_flight), "vkQueueSubmit2");

    const VkSemaphore render_done = swapchain_.render_done(image_index_);
    const VkSwapchainKHR sc = swapchain_.handle();
    VkPresentInfoKHR pi{};
    pi.sType = VK_STRUCTURE_TYPE_PRESENT_INFO_KHR;
    pi.waitSemaphoreCount = 1;
    pi.pWaitSemaphores = &render_done;
    pi.swapchainCount = 1;
    pi.pSwapchains = &sc;
    pi.pImageIndices = &image_index_;
    const VkResult presented = vkQueuePresentKHR(dev_.queue(), &pi);
    if (presented == VK_ERROR_OUT_OF_DATE_KHR || presented == VK_SUBOPTIMAL_KHR) {
        resize_pending_ = true;
    } else {
        vk_ok(presented, "vkQueuePresentKHR");
    }
    frame_index_ = (frame_index_ + 1) % kFramesInFlight;
}

const std::vector<PassStats>& Renderer::pass_stats() const noexcept {
    return graph_->stats();
}

double Renderer::gpu_ms() const noexcept {
    return graph_->gpu_total_ms();
}

const TerrainStats* Renderer::terrain_stats() const noexcept {
    return m_ && m_->terrain ? &m_->terrain->streamer().stats() : nullptr;
}

bool Renderer::terrain_idle() const {
    return !m_ || !m_->terrain || m_->terrain->streamer().idle();
}

Renderer::Exposure Renderer::exposure() const noexcept {
    if (!m_) {
        return {};
    }
    const ExposureGpu e = m_->exposure.last();
    return {static_cast<double>(e.ev100), static_cast<double>(e.average_luminance)};
}

std::uint64_t Renderer::gpu_memory_bytes() const noexcept {
    return gpu_->allocated_bytes();
}

}  // namespace viper::render
