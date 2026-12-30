// The renderer's frame loop and scene orchestration. What each part draws
// lives in its own module (atmosphere, terrain_pass, hud_pass, cockpit_pass,
// tonemap_pass, screenshot, ui_layer); this file owns the frames in flight,
// the frame uniforms and the scene target, and puts the passes in order.
#include "atmosphere.hpp"
#include "clouds_pass.hpp"
#include "cockpit_pass.hpp"
#include "context.hpp"
#include "display_pass.hpp"
#include "edge_rate.hpp"
#include "exposure.hpp"
#include "eye_mask_pass.hpp"
#include "feature.hpp"
#include "fire_pass.hpp"
#include "hud_pass.hpp"
#include "model_pass.hpp"
#include "resolve_pass.hpp"
#include "rml_pass.hpp"
#include "screenshot.hpp"
#include "shader_types.hpp"
#include "stress_pass.hpp"
#include "terrain_pass.hpp"
#include "tonemap_pass.hpp"
#include "ui_layer.hpp"
#include "view_target.hpp"

#include <viper/core/log.hpp>
#include <viper/core/profile.hpp>
#include <viper/platform/platform.hpp>
#include <viper/render/clouds.hpp>
#include <viper/render/renderer.hpp>
#include <viper/sim/geo.hpp>

#include <algorithm>
#include <cmath>
#include <cstring>
#include <format>
#include <optional>
#include <ranges>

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

// The sky frame at an eye (rows in ECEF): x towards the sun's azimuth, y
// completing the right-handed set, z the geodetic up. The sky-view table and
// the haze volume are laid out in it.
Mat3d sky_frame(const sim::Vec3& eye, const sim::Vec3& sun_dir) {
    const sim::geo::Geodetic geo = sim::geo::to_geodetic(eye);
    const sim::Vec3 up = -sim::geo::ned_frame(geo.latitude, geo.longitude).down;
    const sim::Vec3 sun = sim::normalized(sun_dir);
    sim::Vec3 x = sun - up * sim::dot(sun, up);
    if (sim::dot(x, x) < 1e-12) {  // sun at the zenith or nadir: any horizontal axis
        x = std::abs(up.z) < 0.9 ? sim::cross(up, sim::Vec3{0, 0, 1})
                                 : sim::cross(up, sim::Vec3{1, 0, 0});
    }
    x = sim::normalized(x);
    return Mat3d{{x, sim::cross(up, x), up}};
}

// Scene target size for an output size and render scale.
VkExtent2D scaled(VkExtent2D out, double scale) {
    const double s = std::clamp(scale, 0.25, 2.0);
    return {std::max(1U, static_cast<std::uint32_t>(std::lround(out.width * s))),
            std::max(1U, static_cast<std::uint32_t>(std::lround(out.height * s)))};
}

// The window shows the left eye (VR): the middle of the eye image with the
// window's shape, scaled to fill it.
void add_mirror_pass(RenderGraph& graph, Image& eye, Image& window, VkExtent2D out) {
    graph.add_pass("mirror", {{&eye, Use::TransferSrc}, {&window, Use::TransferDst}},
                   [&eye, &window, out](PassContext& c) {
                       const double ew = eye.extent.width;
                       const double eh = eye.extent.height;
                       const double aspect =
                           static_cast<double>(out.width) / std::max(1U, out.height);
                       double w = ew;
                       double h = ew / aspect;
                       if (h > eh) {
                           h = eh;
                           w = eh * aspect;
                       }
                       const auto x0 = static_cast<std::int32_t>((ew - w) * 0.5);
                       const auto y0 = static_cast<std::int32_t>((eh - h) * 0.5);
                       VkImageBlit2 region{};
                       region.sType = VK_STRUCTURE_TYPE_IMAGE_BLIT_2;
                       region.srcSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 0, 1};
                       region.srcOffsets[0] = {x0, y0, 0};
                       region.srcOffsets[1] = {x0 + static_cast<std::int32_t>(w),
                                               y0 + static_cast<std::int32_t>(h), 1};
                       region.dstSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 0, 1};
                       region.dstOffsets[1] = {static_cast<std::int32_t>(out.width),
                                               static_cast<std::int32_t>(out.height), 1};
                       VkBlitImageInfo2 bi{};
                       bi.sType = VK_STRUCTURE_TYPE_BLIT_IMAGE_INFO_2;
                       bi.srcImage = eye.image;
                       bi.srcImageLayout = VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL;
                       bi.dstImage = window.image;
                       bi.dstImageLayout = VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL;
                       bi.regionCount = 1;
                       bi.pRegions = &region;
                       bi.filter = VK_FILTER_LINEAR;
                       vkCmdBlitImage2(c.cmd, &bi);
                   });
}

}  // namespace

std::string_view debug_view_name(DebugView v) noexcept {
    switch (v) {
        case DebugView::Final: return "final";
        case DebugView::Depth: return "depth";
        case DebugView::Velocity: return "velocity";
        case DebugView::Luminance: return "luminance";
        case DebugView::Photos: return "photos";
        case DebugView::Rays: return "rays";
        case DebugView::Waiting: return "waiting";
        case DebugView::Lines: return "lines";
        case DebugView::TriangleSize: return "triangle-size";
    }
    return "final";
}

std::optional<DebugView> parse_debug_view(std::string_view name) noexcept {
    for (const DebugView v : {DebugView::Final, DebugView::Depth, DebugView::Velocity,
                              DebugView::Luminance, DebugView::Photos, DebugView::Rays,
                              DebugView::Waiting, DebugView::Lines, DebugView::TriangleSize}) {
        if (name == debug_view_name(v)) {
            return v;
        }
    }
    return std::nullopt;
}

// One view's GPU state (R1): its scene target, the sets that read it, its
// frame sets (uniforms: its cameras), and for views beyond the main one the
// image it is tonemapped into, as the UI's texture. Kept by name across
// frames; a view that leaves the scene is retired (deferred destruction).
struct ViewState {
    std::string name;
    ViewTarget target;
    VkDescriptorSet resolve_source = VK_NULL_HANDLE;
    VkDescriptorSet tonemap_source = VK_NULL_HANDLE;
    std::array<Buffer, kFramesInFlight> uniforms{};
    std::array<VkDescriptorSet, kFramesInFlight> sets{};  // frame set (set 0) per slot
    Image output;                                         // extra views only
    std::uint64_t ui_texture = 0;
    std::uint64_t last_drawn_ns = 0;
    bool drawn_once = false;
    std::array<bool, kFramesInFlight> sun_bound{};  // main view: the sun maps are in its sets
    sim::Vec3 ref_eye{};  // its first camera: positions on the GPU are relative to it
};

// Declared in order of construction; destroyed in reverse, the context last.
struct Renderer::Modules {
    explicit Modules(Gpu& gpu)
        : ctx(gpu),
          atmosphere(ctx),
          exposure(ctx),
          eye_mask(ctx),
          hud(ctx),
          displays(ctx),
          cockpit(ctx, displays),
          models(ctx, &displays),
          fires(ctx, atmosphere),
          resolve(ctx),
          tonemap(ctx),
          screenshot(gpu),
          view_shot(gpu),
          edge_rate(gpu) {}

    RenderContext ctx;
    Atmosphere atmosphere;
    AutoExposure exposure;
    EyeMaskPass eye_mask;
    HudPass hud;
    DisplayPass displays;
    CockpitPass cockpit;
    ModelPass models;
    FirePass fires;
    ResolvePass resolve;
    TonemapPass tonemap;
    Screenshot screenshot;
    Screenshot view_shot;  // an extra view's picture
    std::string view_shot_name;
    EdgeRate edge_rate;                    // of the main view
    std::unique_ptr<TerrainPass> terrain;  // null without a theatre
    std::unique_ptr<StressPass> stress;    // null unless a stress scene was added
    std::unique_ptr<CloudsPass> clouds;    // null until set_sky()
    std::unique_ptr<UiLayer> ui;
    std::unique_ptr<RmlPass> rml;  // product UI (RmlUi); null if it could not start
    // The features in the order they draw (R2): adding one is one line here.
    std::vector<Feature*> features;
    std::vector<ViewState> views;            // [0] is the main view
    std::vector<TargetFormat> formats;       // what the scene pipelines were built for
    const Image* main_hud_source = nullptr;  // target the HUD and exposure sets read

    void list_features() {
        features.clear();
        features.push_back(&displays);  // first: the cockpit and models find its images
        // What hides much comes before what it hides.
        features.push_back(&eye_mask);
        features.push_back(&cockpit);
        if (stress) {
            features.push_back(stress.get());  // before the terrain its solids hide
        }
        if (terrain) {
            features.push_back(terrain.get());
        }
        features.push_back(&models);      // before the sky, which then skips them
        features.push_back(&atmosphere);  // the sky, where the terrain left depth cleared
        if (clouds) {
            features.push_back(clouds.get());  // after resolve: no scene-pass draws
        }
        features.push_back(&fires);  // over the clouds, or under them in the scene pass
        features.push_back(&hud);    // on the output
    }
};

Renderer::Renderer(platform::Window& window, platform::VulkanDevice& device,
                   const RendererOptions& options)
    : window_(window), dev_(device), options_(options), swapchain_(device) {
    gpu_ = std::make_unique<Gpu>(device, options.pipeline_cache_dir);
    graph_ = std::make_unique<RenderGraph>(*gpu_);
    std::uint32_t w = 0;
    std::uint32_t h = 0;
    window_.pixel_size(w, h);
    if (!swapchain_.create(w == 0 ? 1 : w, h == 0 ? 1 : h)) {
        return;
    }
    m_ = std::make_unique<Modules>(*gpu_);
    if (!m_->ctx.ok() || !m_->atmosphere.ok() || !m_->exposure.ok() || !m_->eye_mask.ok() ||
        !m_->hud.ok() || !m_->displays.ok() || !m_->cockpit.ok() || !m_->models.ok() ||
        !m_->resolve.ok() || !m_->tonemap.ok()) {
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
    m_->list_features();
    if (!create_frames()) {
        return;
    }
    if (!create_output_pipelines(swapchain_.format())) {
        VIPER_LOG_ERROR("render", "cannot build the output pipelines");
        return;
    }
    m_->ui = std::make_unique<UiLayer>(window_, dev_, swapchain_);
    if (!m_->ui->ok()) {
        return;
    }
    m_->rml = std::make_unique<RmlPass>(m_->ctx);
    if (!m_->rml->ok()) {
        VIPER_LOG_WARN("render", "no product UI: its GPU resources could not be created");
        m_->rml.reset();
    }
    ok_ = true;
    const MemoryBudget mem = gpu_->memory_budget();
    VIPER_LOG_INFO("render",
                   "renderer ready: {} frames in flight, render graph, reverse-Z, "
                   "{} MB GPU memory, {} MB left",
                   kFramesInFlight, mem.ours >> 20, mem.left() >> 20);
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
        for (ViewState& v : m_->views) {
            retire_view(v);
        }
        m_->views.clear();
        gpu_->flush_deferred();  // the device is idle: the views' UI textures go now
        m_->ui.reset();          // ImGui first: it holds swapchain-format pipelines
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

Rml::RenderInterface* Renderer::ui_render_interface() noexcept {
    return m_ ? m_->rml.get() : nullptr;
}

bool Renderer::handle_event(const SDL_Event& event) {
    return ok_ && m_->ui->handle_event(event);
}

std::optional<ModelId> Renderer::add_model(const asset::Model& model, std::string_view name) {
    if (!ok_) {
        return std::nullopt;
    }
    return m_->models.add(model, name);
}

void Renderer::remove_model(ModelId id) {
    if (m_) {
        m_->models.remove(id);
    }
}

void Renderer::set_eye_mask(std::span<const float2> left, std::span<const float2> right) {
    if (ok_) {
        m_->eye_mask.set_mesh(left, right);
    }
}

bool Renderer::add_stress_scene(const stress::StressContent& content, bool verify) {
    if (!ok_ || m_->stress) {
        return false;
    }
    auto pass = std::make_unique<StressPass>(m_->ctx);
    if (!pass->load(content, verify)) {
        return false;  // logged
    }
    // Formats already built (a scene added after the first frame) need its pipelines too.
    for (const TargetFormat& f : m_->formats) {
        if (!pass->create_pipelines(f)) {
            return false;
        }
    }
    m_->stress = std::move(pass);
    m_->list_features();
    return true;
}

bool Renderer::set_sky(const clouds::Weather& sky, std::vector<clouds::Place> places) {
    if (!ok_) {
        VIPER_LOG_ERROR("render", "clouds: the renderer is not running");
        return false;
    }
    const std::uint64_t start_ns = platform::monotonic_ns();
    vkDeviceWaitIdle(dev_.device());
    if (m_->clouds) {
        // Two of them would take too much memory: the old one goes first.
        m_->clouds.reset();
        m_->list_features();
        gpu_->flush_deferred();
    }
    auto pass = std::make_unique<CloudsPass>(m_->ctx, m_->atmosphere, sky, std::move(places));
    bool built = pass->ok();  // logged
    for (const TargetFormat& f : m_->formats) {
        built = built && pass->create_pipelines(f);
    }
    if (built) {
        VIPER_LOG_INFO("render", "clouds: {} in {:.2f} s", clouds::weather_text(sky),
                       static_cast<double>(platform::monotonic_ns() - start_ns) * 1e-9);
        m_->clouds = std::move(pass);
        m_->list_features();
    }
    for (const ViewState& v : m_->views) {
        bind_cloud_shade(v.sets);
    }
    return built;
}

void Renderer::bind_cloud_shade(std::span<const VkDescriptorSet> sets) const {
    for (const VkDescriptorSet set : sets) {
        if (m_->clouds) {
            m_->clouds->write_frame_set(set);
            continue;
        }
        // Any volume will do: without clouds cloud_shade() does not read it.
        DescriptorWriter()
            .image(kCloudShade, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER,
                   m_->atmosphere.aerial().view, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL,
                   m_->ctx.linear_clamp())
            .write(dev_.device(), set);
    }
}

void Renderer::set_places(std::vector<clouds::Place> places) {
    if (ok_ && m_->clouds) {
        m_->clouds->set_places(std::move(places));
    }
}

const clouds::Weather* Renderer::sky() const noexcept {
    return m_ && m_->clouds ? &m_->clouds->sky() : nullptr;
}

bool Renderer::sky_settled() const noexcept {
    return m_ && (!m_->clouds || m_->clouds->settled());
}

const StressStats* Renderer::stress_stats() const noexcept {
    return m_ && m_->stress ? &m_->stress->stats() : nullptr;
}

std::span<const clouds::RayCounts> Renderer::cloud_rays() const noexcept {
    return m_ && m_->clouds ? m_->clouds->ray_counts() : std::span<const clouds::RayCounts>{};
}

std::optional<VkExtent2D> Renderer::clouds_march_extent() const noexcept {
    if (!m_ || !m_->clouds) {
        return std::nullopt;
    }
    const VkExtent2D e = m_->clouds->march_extent();
    return e.width == 0 ? std::nullopt : std::optional<VkExtent2D>{e};
}

void Renderer::request_screenshot(const std::filesystem::path& png, std::string_view about) {
    if (m_) {
        m_->screenshot.request(png, about);
    }
}

bool Renderer::screenshot_due() const noexcept {
    return m_ && m_->screenshot.due();
}

bool Renderer::screenshot_pending() const noexcept {
    return m_ && (m_->screenshot.pending() || m_->view_shot.pending());
}

void Renderer::request_view_screenshot(std::string_view view, const std::filesystem::path& png) {
    if (m_) {
        m_->view_shot_name = std::string{view};
        m_->view_shot.request(png);
    }
}

void Renderer::fail(std::string_view what) {
    if (ok_) {
        VIPER_LOG_ERROR("render", "the renderer stops: {}", what);
    }
    ok_ = false;
}

void Renderer::wait_other_frames() {
    std::vector<VkFence> fences;
    for (std::uint32_t i = 0; i < frames_.size(); ++i) {
        if (i != frame_index_) {
            fences.push_back(frames_[i].in_flight);
        }
    }
    if (!fences.empty()) {
        vkWaitForFences(dev_.device(), static_cast<std::uint32_t>(fences.size()), fences.data(),
                        VK_TRUE, UINT64_MAX);
    }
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
    // Kept per output format: a resize builds nothing new.
    if (!create_output_pipelines(swapchain_.format())) {
        fail("cannot build the output pipelines");
        return false;
    }
    resize_pending_ = false;
    ++rebuilds_;
    VIPER_LOG_DEBUG("render", "swapchain rebuilt: {}x{}", w, h);
    return true;
}

bool Renderer::begin_frame(bool headset) {
    VIPER_PROFILE_ZONE("render.begin_frame");
    if (!ok_) {
        return false;
    }
    bool window = true;
    if (resize_pending_ || swapchain_.handle() == VK_NULL_HANDLE) {
        window = rebuild_swapchain();
        if (!window && !headset) {
            return false;
        }
    }
    Frame& f = frames_[frame_index_];
    const VkDevice d = dev_.device();
    vkWaitForFences(d, 1, &f.in_flight, VK_TRUE, UINT64_MAX);
    gpu_->begin_frame();  // destroys what the frames before were the last to use
    m_->screenshot.finish(frame_index_);
    m_->view_shot.finish(frame_index_);

    // With the headset setting the pace, take a window image only if one is
    // free now (timeout 0): a 60 Hz window must not hold back a 90 Hz headset.
    // With the mirror off there is no window image at all: the submit then
    // waits on nothing outside the eyes.
    window_image_ = false;
    if (window && swapchain_.handle() != VK_NULL_HANDLE && !(headset && !options_.mirror)) {
        const VkResult acquired =
            vkAcquireNextImageKHR(d, swapchain_.handle(), headset ? 0 : UINT64_MAX,
                                  f.image_acquired, VK_NULL_HANDLE, &image_index_);
        if (acquired == VK_SUCCESS) {
            window_image_ = true;
        } else if (acquired == VK_SUBOPTIMAL_KHR) {
            window_image_ = true;
            resize_pending_ = true;  // draw this one, rebuild after present
        } else if (acquired == VK_ERROR_OUT_OF_DATE_KHR) {
            resize_pending_ = true;
        } else if (acquired != VK_NOT_READY && acquired != VK_TIMEOUT) {
            VIPER_LOG_ERROR("render", "vkAcquireNextImageKHR: {}",
                            platform::vk_result_name(acquired));
        }
    }
    if (!window_image_ && !headset) {
        return false;
    }
    vkResetFences(d, 1, &f.in_flight);
    graph_->begin(frame_index_);
    m_->ui->new_frame();
    frame_started_ = true;
    return true;
}

bool Renderer::create_output_pipelines(VkFormat format) {
    if (!m_->tonemap.create_pipelines(format)) {
        return false;
    }
    return std::all_of(m_->features.begin(), m_->features.end(),
                       [format](Feature* f) { return f->create_output_pipelines(format); });
}

bool Renderer::create_view_sets(ViewState& v) {
    const Atmosphere& a = m_->atmosphere;
    const VkSampler s = m_->ctx.linear_clamp();
    constexpr VkImageLayout kRead = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
    constexpr VkDescriptorType kSampled = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
    for (std::uint32_t i = 0; i < kFramesInFlight; ++i) {
        v.uniforms[i] =
            gpu_->create_buffer(sizeof(FrameUniforms), VK_BUFFER_USAGE_UNIFORM_BUFFER_BIT, true,
                                std::format("frame uniforms ({})", v.name));
        v.sets[i] = m_->ctx.allocate(m_->ctx.frame_layout());
        if (v.uniforms[i].buffer == VK_NULL_HANDLE || v.sets[i] == VK_NULL_HANDLE) {
            return false;
        }
        DescriptorWriter()
            .buffer(kFrameUniforms, VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER, v.uniforms[i])
            .image(kTransmittanceLut, kSampled, a.transmittance().view, kRead, s)
            .image(kMultiscatterLut, kSampled, a.multiscatter().view, kRead, s)
            .image(kSkyviewLut, kSampled, a.skyview().view, kRead, s)
            .image(kAerialLut, kSampled, a.aerial().view, kRead, s)
            .buffer(kExposureBuffer, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, m_->exposure.buffer())
            .buffer(kSkyIrradianceBuffer, VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER, a.sky_irradiance())
            .image(kAirPlaces, kSampled, m_->atmosphere.air_places().view, kRead, a.repeating())
            .write(dev_.device(), v.sets[i]);
    }
    bind_cloud_shade(v.sets);
    return true;
}

void Renderer::retire_target(ViewState& v) {
    m_->ctx.free_later(v.resolve_source);
    m_->ctx.free_later(v.tonemap_source);
    destroy_view_target(*gpu_, v.target);
}

void Renderer::retire_view(ViewState& v) {
    retire_target(v);
    for (std::uint32_t i = 0; i < kFramesInFlight; ++i) {
        gpu_->destroy_later(v.uniforms[i]);
        m_->ctx.free_later(v.sets[i]);
    }
    if (v.ui_texture != 0 && m_->ui) {
        m_->ui->remove_texture_later(*gpu_, v.ui_texture);
        v.ui_texture = 0;
    }
    gpu_->destroy_later(v.output);
}

// The views drawn this frame, in order: the main view, then each extra view
// that is due (its rate). Their states are found or made by name; extra
// views no longer in the scene are retired.
void Renderer::record_scene(const Scene& scene, Image* swap, std::span<const EyeOutput> eyes) {
    Modules& m = *m_;
    const RenderSettings& rs = scene.settings;
    graph_->set_counting(rs.count_triangles);
    const bool vr = eyes.size() == 2 && scene.views.size() >= 2;
    const std::uint64_t now_ns = platform::monotonic_ns();

    // --- the views and their formats ------------------------------------------------------
    struct Drawn {
        ViewState* state;
        std::vector<SceneView> cameras;
        FeatureMask features;
        VkExtent2D extent;  // scene target
        TargetFormat format;
        const ViewSpec* spec;  // null for the main view
    };
    TargetFormat main_format;
    main_format.views =
        vr ? 2U
           : static_cast<std::uint32_t>(std::clamp<std::size_t>(scene.views.size(), 1, kMaxViews));
    main_format.samples = supported_samples(*gpu_, rs.msaa);
    // The velocity target needs its own write mask (independentBlend, on
    // every desktop GPU); without it there is no velocity.
    if ((rs.velocity || rs.debug_view == DebugView::Velocity) && gpu_->independent_blend()) {
        main_format.velocity = VK_FORMAT_R16G16_SFLOAT;
    }
    main_format.triangles = shows_triangles(rs.debug_view) && gpu_->barycentrics();
    if (m.views.empty() || m.views[0].name != "main") {
        m.views.insert(m.views.begin(), ViewState{});
        m.views[0].name = "main";
        if (!create_view_sets(m.views[0])) {
            fail("cannot create the main view's frame sets");
            return;
        }
    }
    // Extra views: keep the ones still in the scene, make the new ones.
    for (std::size_t i = 1; i < m.views.size();) {
        const bool wanted =
            std::any_of(scene.extra_views.begin(), scene.extra_views.end(),
                        [&](const ViewSpec& s) { return s.name == m.views[i].name; });
        if (wanted) {
            ++i;
            continue;
        }
        retire_view(m.views[i]);
        m.views.erase(m.views.begin() + static_cast<std::ptrdiff_t>(i));
    }
    std::vector<Drawn> drawn;
    FeatureMask main_features = features::kAll;
    if (!scene.cockpit || !scene.cockpit_placeholder) {
        main_features &= ~features::kCockpit;
    }
    if (!vr) {
        main_features &= ~features::kEyeMask;
    }
    drawn.push_back({&m.views[0],
                     {scene.views.begin(), scene.views.begin() + main_format.views},
                     main_features,
                     scaled(vr ? eyes[0].extent : swapchain_.extent(), rs.render_scale),
                     main_format,
                     nullptr});
    for (const ViewSpec& spec : scene.extra_views) {
        auto it = std::find_if(m.views.begin() + 1, m.views.end(),
                               [&](const ViewState& v) { return v.name == spec.name; });
        if (it == m.views.end()) {
            ViewState v;
            v.name = spec.name;
            if (!create_view_sets(v)) {
                fail("cannot create a view's frame sets");
                return;
            }
            m.views.push_back(std::move(v));
            it = m.views.end() - 1;
            drawn[0].state = &m.views[0];  // the vector may have moved
        }
        const bool due =
            !it->drawn_once || spec.rate_hz <= 0.0 ||
            static_cast<double>(now_ns - it->last_drawn_ns) * 1e-9 >= 1.0 / spec.rate_hz - 0.002;
        if (!due) {
            continue;
        }
        TargetFormat f = main_format;
        f.views = 1;
        f.velocity = VK_FORMAT_UNDEFINED;
        f.triangles = false;
        drawn.push_back({&*it,
                         {spec.camera},
                         spec.features & ~(features::kHud | features::kEyeMask),  // the main view's
                         scaled(spec.size, spec.quality),
                         f,
                         &spec});
    }
    // Pointers into m.views are final now.
    for (Drawn& d : drawn) {
        if (d.spec == nullptr) {
            d.state = &m.views[0];
        } else {
            d.state = &*std::find_if(m.views.begin(), m.views.end(),
                                     [&](const ViewState& v) { return v.name == d.spec->name; });
        }
    }

    // --- pipelines: only when the set of formats changes (never on a resize) ---------------
    std::vector<TargetFormat> formats;
    for (const Drawn& d : drawn) {
        if (std::find(formats.begin(), formats.end(), d.format) == formats.end()) {
            formats.push_back(d.format);
        }
    }
    for (const TargetFormat& f : formats) {
        if (std::find(m.formats.begin(), m.formats.end(), f) != m.formats.end()) {
            continue;
        }
        bool built = m.resolve.create_pipelines(f);
        for (Feature* feature : m.features) {
            built = feature->create_pipelines(f) && built;
        }
        if (!built) {
            fail("cannot build the scene pipelines");
            return;
        }
        m.formats.push_back(f);
        ++pipeline_builds_;
    }
    if (m.formats.size() > formats.size()) {
        // A format no view uses (MSAA or a view count changed): its
        // pipelines go once the frames in flight are done with them.
        m.formats = formats;
        m.resolve.retain_pipelines(formats);
        for (Feature* feature : m.features) {
            feature->retain_pipelines(formats);
        }
    }

    // --- targets -------------------------------------------------------------------------
    for (Drawn& d : drawn) {
        ViewState& v = *d.state;
        if (v.target.valid() && v.target.extent.width == d.extent.width &&
            v.target.extent.height == d.extent.height && v.target.format == d.format) {
            continue;
        }
        if (d.spec == nullptr) {
            // The HUD's and exposure's sets read the main target: the other
            // frame in flight must be done with them before they change.
            wait_other_frames();
        }
        retire_target(v);
        v.target = create_view_target(*gpu_, d.extent, d.format);
        if (!v.target.valid()) {
            fail("cannot create a view's scene target");
            return;
        }
        for (Image* img : {&v.target.color, &v.target.depth, &v.target.msaa,
                           &v.target.depth_resolved, &v.target.velocity, &v.target.velocity_msaa}) {
            if (img->image != VK_NULL_HANDLE && d.spec != nullptr) {
                img->name = std::format("{} ({})", img->name, v.name);
            }
        }
        v.resolve_source = m.resolve.create_source(v.target);
        v.tonemap_source = m.tonemap.create_source(v.target);
        if (v.tonemap_source == VK_NULL_HANDLE) {
            fail("cannot create a view's descriptor sets");
            return;
        }
        if (d.spec == nullptr) {
            m.hud.set_source(v.target);
            m.exposure.set_source(v.target);
        }
    }
    for (Drawn& d : drawn) {
        if (d.spec == nullptr) {
            continue;
        }
        ViewState& v = *d.state;
        if (v.output.image != VK_NULL_HANDLE && v.output.extent.width == d.spec->size.width &&
            v.output.extent.height == d.spec->size.height) {
            continue;
        }
        if (v.ui_texture != 0) {
            m.ui->remove_texture_later(*gpu_, v.ui_texture);
            v.ui_texture = 0;
        }
        gpu_->destroy_later(v.output);
        ImageDesc od;
        od.format = VK_FORMAT_R8G8B8A8_UNORM;
        od.extent = {std::max(1U, d.spec->size.width), std::max(1U, d.spec->size.height), 1};
        od.usage = VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_SAMPLED_BIT |
                   VK_IMAGE_USAGE_TRANSFER_SRC_BIT;
        v.output = gpu_->create_image(od, std::format("{} output", v.name));
        if (v.output.image == VK_NULL_HANDLE || !create_output_pipelines(od.format)) {
            fail("cannot create a view's output image");
            return;
        }
        v.ui_texture = m.ui->add_texture(v.output.view);
        v.drawn_once = false;
    }

    // --- uniforms, one frame set per view ---------------------------------------------------
    // The sky tables and the haze volume are built once, around the main
    // view's first eye: every view reads them in that frame.
    const sim::Vec3 shared_ref = scene.views[0].eye;
    const double eye_h = std::max(sim::geo::to_geodetic(shared_ref).height.si(), 1.0);
    std::vector<CullView> cull;
    const bool cloud_shade = m.clouds && scene.settings.clouds_on;
    const clouds::Weather sky_now = m.clouds ? m.clouds->sky() : clouds::Weather{};
    for (const Drawn& d : drawn) {
        ViewState& v = *d.state;
        const VkExtent2D ext = d.extent;
        FrameUniforms u{};
        const sim::Vec3 ref = d.cameras[0].eye;
        v.ref_eye = ref;
        for (std::uint32_t i = 0; i < d.format.views; ++i) {
            const SceneView& c = d.cameras[i];
            const sim::Vec3 offset = c.ecef_to_cam * (ref - c.eye);
            const float4x4 view = to_float4x4(c.ecef_to_cam, to_float(offset));
            u.views[i].view_proj = reverse_z_infinite(c.fov, rs.near_plane) * view;
            u.views[i].cam_to_ecef = to_float4x4(c.ecef_to_cam.transposed());
            u.views[i].fov = {static_cast<float>(c.fov.left), static_cast<float>(c.fov.right),
                              static_cast<float>(c.fov.up), static_cast<float>(c.fov.down)};
            const sim::geo::Geodetic geo = sim::geo::to_geodetic(c.eye);
            const sim::geo::NedFrame ned = sim::geo::ned_frame(geo.latitude, geo.longitude);
            u.views[i].eye_up = to_float4(-ned.down, static_cast<float>(geo.height.si()));
            u.views[i].viewport = {static_cast<float>(ext.width), static_cast<float>(ext.height),
                                   1.0F / static_cast<float>(ext.width),
                                   1.0F / static_cast<float>(ext.height)};
            const clouds::FieldEye field = clouds::field_eye(
                c.eye, -ned.down, geo.height.si(), Atmosphere::kBottomRadiusKm * 1e3,
                static_cast<double>(sky_now.around ? VIPER_AROUND_M : VIPER_CLOUDS_MAP_M),
                scene.cloud_drift);
            u.views[i].cloud_eye = {field.place[0], field.place[1], field.offset[0],
                                    field.offset[1]};
            cull.push_back({c.eye, c.ecef_to_cam, c.fov,
                            static_cast<double>(ext.height) / (c.fov.up + c.fov.down)});
        }
        u.cockpit = to_float4x4(scene.body_to_ecef, to_float(scene.design_eye - ref));
        u.body_to_ecef = to_float4x4(scene.body_to_ecef);
        u.sun_dir = to_float4(sim::normalized(scene.sun_dir),
                              static_cast<float>(std::cos(kSunAngularRadius)));
        u.sun_illum = {kSunIlluminance, kSunIlluminance, kSunIlluminance, sky_now.depth};
        u.atmo = {static_cast<float>(Atmosphere::kBottomRadiusKm),
                  static_cast<float>(Atmosphere::kTopRadiusKm),
                  static_cast<float>(Atmosphere::kBottomRadiusKm + eye_h * 1e-3),
                  static_cast<float>(Atmosphere::aerial_range_km(eye_h))};
        const Mat3d sky = sky_frame(shared_ref, scene.sun_dir);
        u.sky_frame = to_float4x4(sky);
        const float3 cloud_sun = clouds::field_sun(sim::normalized(scene.sun_dir), sky.r[2]);
        const std::span<const clouds::Place> places =
            cloud_shade ? m.clouds->places() : std::span<const clouds::Place>{};
        // What the clouds leave of the light where the eye is.
        const auto eye = static_cast<float>(eye_h);
        clouds::AirOver over{{1.0F, 1.0F, 1.0F}, {}};
        if (!places.empty()) {
            const gpu::vec4& at = u.views[0].cloud_eye;
            over = clouds::air_over(
                sky_now, clouds::place_at(places, clouds::places_wide(sky_now), at.x, at.y),
                cloud_sun.z, eye);
        } else if (cloud_shade) {
            over.left = clouds::light_left(sky_now, cloud_sun.z);
            over.air = clouds::air_around(sky_now, over.left, eye);
        }
        u.cloud_east =
            to_float4(clouds::field_frame().east, cloud_shade ? over.left.under_high : 0.0F);
        u.cloud_sun = {cloud_sun.x, cloud_sun.y, cloud_sun.z, sky_now.base};
        u.cloud_north = to_float4(clouds::field_frame().north, 1.0F - over.left.under_low);
        u.mist = over.air.mist;
        u.air_shade = over.air.shade;
        u.cloud_look = {sky_now.heap > 0.0F ? 0.62F : 1.0F, over.left.again,
                        places.empty() ? 0.0F : 1.0F, sky_now.around ? 1.0F : 0.0F};
        if (d.spec == nullptr && !places.empty()) {
            std::vector<gpu::AirPlace> air;
            air.reserve(places.size());
            for (const clouds::Place& p : places) {
                const clouds::AirOver there = clouds::air_over(sky_now, p, cloud_sun.z, eye);
                air.push_back({there.air.shade,
                               there.air.mist,
                               {1.0F - there.left.under_low, p.veil, p.lid, there.mid_takes}});
            }
            m.atmosphere.set_air_places(air, frame_index_);
        }
        if (d.spec == nullptr) {
            m.atmosphere.set_mist(u.mist);
        }
        u.hud_rect = {static_cast<float>(scene.hud_field[0] * kD2R),
                      static_cast<float>(scene.hud_field[1] * kD2R),
                      static_cast<float>(scene.hud_field[2] * kD2R),
                      static_cast<float>(scene.hud_field[3] * kD2R)};
        // HUD green, written as an already exposed value so its brightness
        // does not follow the scene's (the pilot sets it with the knob).
        const auto hud_k = static_cast<float>(rs.hud_brightness);
        u.hud_color = {0.25F * hud_k, 1.6F * hud_k, 0.45F * hud_k, 0.0F};
        u.params = {rs.debug_view == DebugView::Photos         ? VIPER_VIEW_PHOTOS
                    : rs.debug_view == DebugView::Lines        ? VIPER_VIEW_LINES
                    : rs.debug_view == DebugView::TriangleSize ? VIPER_VIEW_SIZES
                                                               : 0.0F,
                    static_cast<float>(d.format.views), static_cast<float>(rs.relief),
                    static_cast<float>(rs.mie)};
        u.ground_albedo = {kGroundAlbedo[0], kGroundAlbedo[1], kGroundAlbedo[2], 0.0F};
        std::memcpy(v.uniforms[frame_index_].mapped, &u, sizeof(u));
    }
    const VkDescriptorSet main_set = m.views[0].sets[frame_index_];

    // --- 1. extract, 2. prepare: once for all views ----------------------------------------
    if (m.stress) {
        m.stress->set_settled(terrain_idle());
    }
    m.fires.set_sky(cloud_shade ? &sky_now : nullptr,
                    cloud_shade ? m.clouds->places() : std::span<const clouds::Place>{});
    for (Feature* f : m.features) {
        f->extract(scene, cull, frame_index_);
    }
    // The sun maps into the main view's frame set, the first frame each slot
    // uses them: this slot's set is not in use.
    if (m.stress && m.stress->sun_shadows_active() && !m.views[0].sun_bound[frame_index_]) {
        m.stress->sun_maps()->write_frame_set(m.views[0].sets[frame_index_], frame_index_);
        m.views[0].sun_bound[frame_index_] = true;
    }
    PrepareContext prep{*graph_, main_set, frame_index_, {}};
    for (Feature* f : m.features) {
        f->prepare(prep);
    }

    // --- 3. each view's passes -------------------------------------------------------------
    const DebugView output_view =
        shown_as_picture(rs.debug_view) ? DebugView::Final : rs.debug_view;
    const TonemapPass::DebugView debug{static_cast<int>(output_view), rs.near_plane};
    for (const Drawn& d : drawn) {
        ViewState& v = *d.state;
        const std::string_view view_name =
            d.spec != nullptr ? std::string_view{d.spec->name} : "main";
        if (d.spec == nullptr) {
            std::vector<Fov> seen;
            seen.reserve(d.cameras.size());
            for (const SceneView& c : d.cameras) {
                seen.push_back(c.fov);
            }
            m.edge_rate.update(v.target.extent, seen, seen.size() > 1 ? rs.sharp_to : 1.0, false);
        }
        add_view_passes(v, d.features, view_name);
        {
            OverlayContext rc{*graph_,
                              view_name,
                              v.sets[frame_index_],
                              d.cameras,
                              v.target,
                              frame_index_,
                              d.spec == nullptr ? m.edge_rate.next() : nullptr};
            for (Feature* f : m.features) {
                if ((d.features & f->bit()) != 0) {
                    f->add_overlay_passes(rc);
                }
            }
        }
        v.last_drawn_ns = now_ns;
        v.drawn_once = true;
        const VkDescriptorSet set = v.sets[frame_index_];
        if (v.target.multisampled()) {
            m.resolve.add_pass(*graph_, set, v.resolve_source, v.target);
        }
        if (d.spec != nullptr) {
            const VkExtent2D out{v.output.extent.width, v.output.extent.height};
            m.tonemap.add_pass(*graph_, set, v.tonemap_source, v.target, 0, v.output, out,
                               TonemapPass::DebugView{});
            if (m.view_shot_name == v.name) {
                m.view_shot.add_pass(*graph_, v.output, out, true, frame_index_);
            }
            continue;
        }
        const auto output_features = [&](Image& img, std::uint32_t layer, VkExtent2D extent,
                                         bool headset) {
            OutputContext oc{*graph_, set, v.target, layer, img, extent, frame_index_, headset};
            for (Feature* f : m.features) {
                if ((d.features & f->bit()) != 0) {
                    f->add_output_passes(oc);
                }
            }
        };
        if (vr) {
            // Each eye: its layer of the scene target, then what is drawn on
            // the output (the HUD).
            for (std::uint32_t i = 0; i < 2; ++i) {
                const EyeOutput& e = eyes[i];
                if (!create_output_pipelines(e.format)) {
                    fail("cannot build the pipelines for the headset's images");
                    return;
                }
                Image& img = eyes_[i];
                img = {};
                img.image = e.image;
                img.view = e.view;
                img.format = e.format;
                img.extent = {e.extent.width, e.extent.height, 1};
                img.owned = false;  // layout UNDEFINED: every pixel is drawn again
                img.name = i == 0 ? "left eye" : "right eye";
                m.tonemap.add_pass(*graph_, set, v.tonemap_source, v.target, i, img, e.extent,
                                   debug);
                output_features(img, i, e.extent, true);
            }
            if (swap != nullptr) {
                add_mirror_pass(*graph_, eyes_[0], *swap, swapchain_.extent());
            }
            // OpenXR takes the images back in colour attachment layout.
            graph_->add_pass("eyes to runtime",
                             {{&eyes_[0], Use::ColorWrite}, {&eyes_[1], Use::ColorWrite}}, {});
        } else if (swap != nullptr) {
            m.tonemap.add_pass(*graph_, set, v.tonemap_source, v.target, 0, *swap,
                               swapchain_.extent(), debug);
            output_features(*swap, 0, swapchain_.extent(), false);
        }
    }
    views_drawn_ = static_cast<std::uint32_t>(drawn.size());

    // Meter the main view for the next frame.
    ExposureControl ec;
    constexpr double kLongAgo = 1.0e6;  // s
    ec.dt = rs.exposure_at_once   ? kLongAgo
            : last_frame_ns_ != 0 ? static_cast<double>(now_ns - last_frame_ns_) * 1e-9
                                  : 1.0 / 60.0;
    ec.fixed_ev100 = rs.fixed_ev100;
    ec.compensation = rs.exposure_compensation;
    last_frame_ns_ = now_ns;
    m.exposure.add_pass(*graph_, main_set, m.views[0].target,
                        m.atmosphere.sky_irradiance_in_compute(), ec);
}

// One view's scene pass: its features' draws, in the fixed order.
void Renderer::add_view_passes(ViewState& v, FeatureMask mask, std::string_view name) {
    Modules& m = *m_;
    ViewTarget& t = v.target;
    const VkDescriptorSet set = v.sets[frame_index_];
    const bool msaa = t.multisampled();
    const bool velocity = t.format.has_velocity();
    std::vector<ImageUse> uses;
    std::vector<BufferAccess> buffers;
    m.atmosphere.table_uses(uses, buffers);  // frame data: every scene pass reads it
    uses.push_back({msaa ? &t.msaa : &t.color, Use::ColorWrite});
    uses.push_back({&t.depth, Use::DepthWrite});
    if (msaa) {
        uses.push_back({&t.depth_resolved, Use::ResolveWrite});
    }
    if (velocity) {
        uses.push_back({msaa ? &t.velocity_msaa : &t.velocity, Use::ColorWrite});
    }
    std::vector<Feature*> active;
    for (Feature* f : m.features) {
        if ((mask & f->bit()) != 0) {
            f->scene_uses(uses, buffers);
            active.push_back(f);
        }
    }
    const VkResolveModeFlagBits depth_resolve = gpu_->depth_resolve_mode();
    const std::string pass_name = name == "main" ? "scene" : std::format("scene ({})", name);
    const std::uint32_t slot = frame_index_;
    const bool sun_shadows = name == "main" && m.stress && (mask & m.stress->bit()) != 0 &&
                             m.stress->sun_shadows_active();
    graph_->add_pass(pass_name, std::move(uses), std::move(buffers),
                     [this, &t, set, msaa, velocity, depth_resolve, active = std::move(active),
                      slot, sun_shadows, ref = v.ref_eye, name = std::string{name},
                      rate = name == "main" ? m.edge_rate.next() : nullptr](PassContext& c) {
                         // With MSAA the scene goes into the multisampled images; the
                         // resolve pass averages the colour into the target's once all is
                         // laid over it, and depth is resolved here, at the end of the pass.
                         const VkExtent2D ext = t.extent;
                         std::array<VkRenderingAttachmentInfo, 2> colors{};
                         VkRenderingAttachmentInfo& color = colors[0];
                         color.sType = VK_STRUCTURE_TYPE_RENDERING_ATTACHMENT_INFO;
                         color.imageView = msaa ? t.msaa.view : t.color.view;
                         color.imageLayout = VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL;
                         color.loadOp = VK_ATTACHMENT_LOAD_OP_CLEAR;
                         color.storeOp = VK_ATTACHMENT_STORE_OP_STORE;
                         VkRenderingAttachmentInfo& vel = colors[1];
                         vel = color;
                         vel.imageView = msaa ? t.velocity_msaa.view : t.velocity.view;
                         vel.clearValue.color = {{kVelocityNone, kVelocityNone, 0.0F, 0.0F}};
                         VkRenderingAttachmentInfo depth{};
                         depth.sType = VK_STRUCTURE_TYPE_RENDERING_ATTACHMENT_INFO;
                         depth.imageView = t.depth.view;
                         depth.imageLayout = VK_IMAGE_LAYOUT_DEPTH_ATTACHMENT_OPTIMAL;
                         depth.loadOp = VK_ATTACHMENT_LOAD_OP_CLEAR;
                         depth.storeOp = VK_ATTACHMENT_STORE_OP_STORE;
                         depth.clearValue.depthStencil = {0.0F,
                                                          0};  // reverse-Z: 0 is infinitely far
                         if (msaa) {
                             depth.resolveMode = depth_resolve;
                             depth.resolveImageView = t.depth_resolved.view;
                             depth.resolveImageLayout = VK_IMAGE_LAYOUT_DEPTH_ATTACHMENT_OPTIMAL;
                         }
                         VkRenderingInfo ri{};
                         ri.sType = VK_STRUCTURE_TYPE_RENDERING_INFO;
                         ri.pNext = rate;
                         ri.renderArea = {{0, 0}, ext};
                         ri.layerCount = 1;
                         ri.viewMask = t.format.view_mask();
                         ri.colorAttachmentCount = velocity ? 2 : 1;
                         ri.pColorAttachments = colors.data();
                         ri.pDepthAttachment = &depth;
                         vkCmdBeginRendering(c.cmd, &ri);
                         viewport_scissor(c.cmd, ext);
                         const ViewContext vc{*graph_, name, set, ref, t, slot, sun_shadows};
                         const std::uint32_t eyes = name == "main" ? t.format.views : 0;
                         for (const Feature* f : active) {
                             const DrawCount counted = graph_->count(c.cmd, f->name(), eyes);
                             f->draw_scene(c, vc);
                         }
                         for (const Feature* f : std::views::reverse(active)) {
                             const DrawCount counted = graph_->count(c.cmd, f->name(), eyes);
                             f->draw_blended(c, vc);
                         }
                         vkCmdEndRendering(c.cmd);
                     });
}

void Renderer::end_frame(const Scene* scene, const std::array<float, 4>& clear_rgba,
                         std::span<const EyeOutput> eyes) {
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
    if (window_image_) {
        swap.image = swapchain_.image(image_index_);
        swap.view = swapchain_.view(image_index_);
        swap.format = swapchain_.format();
        swap.extent = {swapchain_.extent().width, swapchain_.extent().height, 1};
        swap.owned = false;
        swap.name = "window";
    }
    Image* window = window_image_ ? &swap : nullptr;
    const VkExtent2D ext = swapchain_.extent();
    const bool vr = eyes.size() == 2;

    if (scene != nullptr && !scene->views.empty() && (window != nullptr || vr)) {
        record_scene(*scene, window, eyes);
    } else if (window != nullptr) {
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

    if (window != nullptr) {
        // The product UI (menus) is part of the picture; the screenshot is
        // taken before the debug UI goes on top.
        if (m_->rml) {
            m_->rml->add_pass(*graph_, swap, ext);
        }
        m_->screenshot.add_pass(*graph_, swap, ext, swapchain_.transfer_src(), frame_index_);
        std::vector<Image*> shown;
        for (std::size_t i = 1; i < m_->views.size(); ++i) {
            if (m_->views[i].drawn_once && m_->views[i].output.image != VK_NULL_HANDLE) {
                shown.push_back(&m_->views[i].output);
            }
        }
        m_->ui->add_pass(*graph_, swap, ext, shown);
        graph_->add_pass("present", {{&swap, Use::Present}}, {});
    } else {
        m_->ui->skip();
        if (m_->rml) {
            m_->rml->skip();  // VR without a window image: menus in the headset come later
        }
    }
    graph_->execute(f.cmd);
    vkEndCommandBuffer(f.cmd);

    VkSemaphoreSubmitInfo wait{};
    wait.sType = VK_STRUCTURE_TYPE_SEMAPHORE_SUBMIT_INFO;
    wait.semaphore = f.image_acquired;
    wait.stageMask = VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT;
    VkSemaphoreSubmitInfo signal{};
    signal.sType = VK_STRUCTURE_TYPE_SEMAPHORE_SUBMIT_INFO;
    signal.semaphore = window_image_ ? swapchain_.render_done(image_index_) : VK_NULL_HANDLE;
    signal.stageMask = VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT;
    VkCommandBufferSubmitInfo cbi{};
    cbi.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_SUBMIT_INFO;
    cbi.commandBuffer = f.cmd;
    VkSubmitInfo2 si{};
    si.sType = VK_STRUCTURE_TYPE_SUBMIT_INFO_2;
    si.waitSemaphoreInfoCount = window_image_ ? 1 : 0;
    si.pWaitSemaphoreInfos = &wait;
    si.commandBufferInfoCount = 1;
    si.pCommandBufferInfos = &cbi;
    si.signalSemaphoreInfoCount = window_image_ ? 1 : 0;
    si.pSignalSemaphoreInfos = &signal;
    vk_ok(vkQueueSubmit2(dev_.queue(), 1, &si, f.in_flight), "vkQueueSubmit2");

    if (window_image_) {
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
    }
    window_image_ = false;
    frame_index_ = (frame_index_ + 1) % kFramesInFlight;
}

const std::vector<DrawCounts>& Renderer::draw_counts() const noexcept {
    return graph_->draw_counts();
}

const std::vector<PassStats>& Renderer::pass_stats() const noexcept {
    return graph_->stats();
}

const std::vector<std::string>& Renderer::pass_list() const {
    return graph_->describe();
}

double Renderer::gpu_ms() const noexcept {
    return graph_->gpu_total_ms();
}

double Renderer::gpu_span_ms() const noexcept {
    return graph_->frame_span_ms();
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
    const ExposureData e = m_->exposure.last();
    return {static_cast<double>(e.ev100), static_cast<double>(e.average_luminance)};
}

std::uint64_t Renderer::gpu_memory_bytes() const noexcept {
    return gpu_->allocated_bytes();
}

std::uint64_t Renderer::view_texture(std::string_view name) const {
    if (!m_) {
        return 0;
    }
    for (std::size_t i = 1; i < m_->views.size(); ++i) {
        if (m_->views[i].name == name && m_->views[i].drawn_once) {
            return m_->views[i].ui_texture;
        }
    }
    return 0;
}

MemoryBudget Renderer::gpu_memory_budget() const noexcept {
    return gpu_->memory_budget();
}

}  // namespace viper::render
