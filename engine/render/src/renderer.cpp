#include <viper/core/log.hpp>
#include <viper/core/profile.hpp>
#include <viper/render/renderer.hpp>
#include <viper/sim/geo.hpp>

#include <SDL3/SDL_events.h>
#include <algorithm>
#include <cstring>
#include <fstream>
#include <imgui.h>
#include <imgui_impl_sdl3.h>
#include <imgui_impl_vulkan.h>
#include <stb_image_write.h>

namespace viper::render {

namespace {

// Mirrors FrameUniforms in shaders/common.glsl (std140).
struct ViewGpu {
    float4x4 view_proj;
    float4x4 cam_to_ecef;
    float4 fov;
    float4 eye_up;
    float4 viewport;
};
struct FrameUniforms {
    std::array<ViewGpu, 2> views;
    float4x4 cockpit;
    float4x4 body_to_ecef;
    float4 sun_dir;
    float4 sun_illum;
    float4 atmo;
    float4 hud_rect;
    float4 hud_color;
    float4 params;
    float4 ground_albedo;
};
static_assert(sizeof(ViewGpu) == 176);
static_assert(sizeof(FrameUniforms) == 2 * 176 + 2 * 64 + 7 * 16);

struct HudSegmentGpu {
    float4 a;
    float4 b;
};

constexpr VkExtent3D kTransmittanceSize{256, 64, 1};
constexpr VkExtent3D kMultiscatterSize{32, 32, 1};
constexpr VkExtent3D kSkyviewSize{192, 108, 1};
constexpr std::uint32_t kAerialSize = 32;
constexpr double kBottomRadiusKm = 6360.0;
constexpr double kTopRadiusKm = 6460.0;
constexpr double kAerialRangeKm = 400.0;
constexpr double kSunAngularRadius = 0.2666 * 3.14159265358979323846 / 180.0;

void check_vk(VkResult r) {
    if (r != VK_SUCCESS) {
        VIPER_LOG_ERROR("render", "ImGui Vulkan backend: {}", platform::vk_result_name(r));
    }
}

std::uint32_t groups(std::uint32_t n, std::uint32_t size) {
    return (n + size - 1) / size;
}

void viewport_scissor(VkCommandBuffer cmd, std::uint32_t w, std::uint32_t h) {
    const VkViewport vp{0.0F, 0.0F, static_cast<float>(w), static_cast<float>(h), 0.0F, 1.0F};
    const VkRect2D sc{{0, 0}, {w, h}};
    vkCmdSetViewport(cmd, 0, 1, &vp);
    vkCmdSetScissor(cmd, 0, 1, &sc);
}

}  // namespace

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
    const VkDevice d = dev_.device();
    for (Frame& f : frames_) {
        VkCommandPoolCreateInfo pci{};
        pci.sType = VK_STRUCTURE_TYPE_COMMAND_POOL_CREATE_INFO;
        pci.flags = VK_COMMAND_POOL_CREATE_TRANSIENT_BIT;
        pci.queueFamilyIndex = dev_.queue_family();
        VkCommandBufferAllocateInfo cai{};
        cai.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO;
        cai.level = VK_COMMAND_BUFFER_LEVEL_PRIMARY;
        cai.commandBufferCount = 1;
        VkFenceCreateInfo fci{};
        fci.sType = VK_STRUCTURE_TYPE_FENCE_CREATE_INFO;
        fci.flags = VK_FENCE_CREATE_SIGNALED_BIT;
        VkSemaphoreCreateInfo sci{};
        sci.sType = VK_STRUCTURE_TYPE_SEMAPHORE_CREATE_INFO;
        if (vkCreateCommandPool(d, &pci, nullptr, &f.pool) != VK_SUCCESS) {
            VIPER_LOG_ERROR("render", "cannot create a command pool");
            return;
        }
        cai.commandPool = f.pool;
        if (vkAllocateCommandBuffers(d, &cai, &f.cmd) != VK_SUCCESS ||
            vkCreateFence(d, &fci, nullptr, &f.in_flight) != VK_SUCCESS ||
            vkCreateSemaphore(d, &sci, nullptr, &f.image_acquired) != VK_SUCCESS) {
            VIPER_LOG_ERROR("render", "cannot create per-frame objects");
            return;
        }
    }
    if (!create_scene_resources()) {
        return;
    }

    IMGUI_CHECKVERSION();
    ImGui::CreateContext();
    ImGuiIO& io = ImGui::GetIO();
    io.IniFilename = nullptr;  // no imgui.ini next to the binary; layout is code
    io.ConfigFlags |= ImGuiConfigFlags_NavEnableKeyboard;
    ImGui::StyleColorsDark();
    if (!ImGui_ImplSDL3_InitForVulkan(window_.sdl())) {
        VIPER_LOG_ERROR("render", "ImGui SDL3 backend failed to initialise");
        return;
    }
    color_format_ = swapchain_.format();
    ImGui_ImplVulkan_InitInfo info{};
    info.ApiVersion = VK_API_VERSION_1_3;
    info.Instance = dev_.instance();
    info.PhysicalDevice = dev_.physical();
    info.Device = d;
    info.QueueFamily = dev_.queue_family();
    info.Queue = dev_.queue();
    info.DescriptorPoolSize = 16;
    info.MinImageCount = swapchain_.min_image_count();
    info.ImageCount = swapchain_.image_count();
    info.UseDynamicRendering = true;
    info.PipelineInfoMain.MSAASamples = VK_SAMPLE_COUNT_1_BIT;
    info.PipelineInfoMain.PipelineRenderingCreateInfo.sType =
        VK_STRUCTURE_TYPE_PIPELINE_RENDERING_CREATE_INFO;
    info.PipelineInfoMain.PipelineRenderingCreateInfo.colorAttachmentCount = 1;
    info.PipelineInfoMain.PipelineRenderingCreateInfo.pColorAttachmentFormats = &color_format_;
    info.CheckVkResultFn = check_vk;
    if (!ImGui_ImplVulkan_Init(&info)) {
        ImGui_ImplSDL3_Shutdown();
        VIPER_LOG_ERROR("render", "ImGui Vulkan backend failed to initialise");
        return;
    }
    imgui_ready_ = true;
    ok_ = true;
    VIPER_LOG_INFO("render",
                   "renderer ready: {} frames in flight, render graph, reverse-Z, ImGui {}, "
                   "{:.0f} MB GPU memory",
                   kFramesInFlight, ImGui::GetVersion(),
                   static_cast<double>(gpu_->allocated_bytes()) / 1048576.0);
}

bool Renderer::create_scene_resources() {
    Gpu& g = *gpu_;
    const VkDevice d = g.device();

    const BindingDesc bindings[] = {
        {0, VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER, VK_SHADER_STAGE_ALL},
        {1, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, VK_SHADER_STAGE_ALL},
        {2, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, VK_SHADER_STAGE_ALL},
        {3, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, VK_SHADER_STAGE_ALL},
        {4, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, VK_SHADER_STAGE_ALL},
        {5, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, VK_SHADER_STAGE_ALL},
        {6, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, VK_SHADER_STAGE_ALL},
        {7, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, VK_SHADER_STAGE_ALL},
        {8, VK_DESCRIPTOR_TYPE_STORAGE_IMAGE, VK_SHADER_STAGE_COMPUTE_BIT},
        {9, VK_DESCRIPTOR_TYPE_STORAGE_IMAGE, VK_SHADER_STAGE_COMPUTE_BIT},
        {10, VK_DESCRIPTOR_TYPE_STORAGE_IMAGE, VK_SHADER_STAGE_COMPUTE_BIT},
        {11, VK_DESCRIPTOR_TYPE_STORAGE_IMAGE, VK_SHADER_STAGE_COMPUTE_BIT},
    };
    set_layout_ = create_set_layout(g, bindings);
    pipeline_layout_ = create_pipeline_layout(g, {&set_layout_, 1}, 64);

    const VkDescriptorPoolSize sizes[] = {
        {VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER, kFramesInFlight},
        {VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 6 * kFramesInFlight},
        {VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, kFramesInFlight},
        {VK_DESCRIPTOR_TYPE_STORAGE_IMAGE, 4 * kFramesInFlight},
    };
    VkDescriptorPoolCreateInfo dpi{};
    dpi.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO;
    dpi.maxSets = kFramesInFlight;
    dpi.poolSizeCount = static_cast<std::uint32_t>(std::size(sizes));
    dpi.pPoolSizes = sizes;
    vkCreateDescriptorPool(d, &dpi, nullptr, &descriptor_pool_);

    VkSamplerCreateInfo sci{};
    sci.sType = VK_STRUCTURE_TYPE_SAMPLER_CREATE_INFO;
    sci.magFilter = VK_FILTER_LINEAR;
    sci.minFilter = VK_FILTER_LINEAR;
    sci.mipmapMode = VK_SAMPLER_MIPMAP_MODE_LINEAR;
    sci.addressModeU = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
    sci.addressModeV = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
    sci.addressModeW = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
    sci.maxLod = VK_LOD_CLAMP_NONE;
    vkCreateSampler(d, &sci, nullptr, &linear_clamp_);
    VkPhysicalDeviceFeatures feats{};
    vkGetPhysicalDeviceFeatures(g.physical(), &feats);
    if (feats.samplerAnisotropy == VK_TRUE && dev_.anisotropy()) {
        sci.anisotropyEnable = VK_TRUE;
        sci.maxAnisotropy = std::min(8.0F, g.limits().maxSamplerAnisotropy);
    }
    vkCreateSampler(d, &sci, nullptr, &terrain_sampler_);

    // Atmosphere tables.
    ImageDesc lut;
    lut.format = VK_FORMAT_R16G16B16A16_SFLOAT;
    lut.usage = VK_IMAGE_USAGE_SAMPLED_BIT | VK_IMAGE_USAGE_STORAGE_BIT;
    lut.extent = kTransmittanceSize;
    transmittance_ = g.create_image(lut, "transmittance");
    lut.extent = kMultiscatterSize;
    multiscatter_ = g.create_image(lut, "multiple scattering");
    lut.extent = kSkyviewSize;
    skyview_ = g.create_image(lut, "sky view");
    lut.extent = {kAerialSize * kMaxViews, kAerialSize, kAerialSize};
    lut.type = VK_IMAGE_TYPE_3D;
    lut.view_type = VK_IMAGE_VIEW_TYPE_3D;
    aerial_ = g.create_image(lut, "aerial perspective");

    for (Frame& f : frames_) {
        f.uniforms = g.create_buffer(sizeof(FrameUniforms), VK_BUFFER_USAGE_UNIFORM_BUFFER_BIT,
                                     true, "frame uniforms");
        f.hud = g.create_buffer(sizeof(HudSegmentGpu) * kMaxHudSegments,
                                VK_BUFFER_USAGE_STORAGE_BUFFER_BIT, true, "hud segments");
        f.staging =
            g.create_buffer(kStagingBytes, VK_BUFFER_USAGE_TRANSFER_SRC_BIT, true, "staging");
        VkDescriptorSetAllocateInfo ai{};
        ai.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO;
        ai.descriptorPool = descriptor_pool_;
        ai.descriptorSetCount = 1;
        ai.pSetLayouts = &set_layout_;
        vkAllocateDescriptorSets(d, &ai, &f.set);
        if (f.uniforms.buffer == VK_NULL_HANDLE || f.hud.buffer == VK_NULL_HANDLE ||
            f.staging.buffer == VK_NULL_HANDLE) {
            return false;
        }
    }

    if (!options_.theatre.empty()) {
        TerrainOptions to = options_.terrain;
        to.theatre = options_.theatre;
        terrain_ = std::make_unique<TerrainRenderer>(g, to);
        if (!terrain_->ok()) {
            terrain_.reset();
        }
    }
    // A 1-layer stand-in so the descriptor is valid without terrain.
    if (!terrain_) {
        VIPER_LOG_WARN("render", "no terrain: {}",
                       options_.theatre.empty() ? "no theatre given" : "theatre failed to load");
    }

    // Cockpit mesh.
    const CockpitMesh mesh = build_cockpit(15.0, -15.0, 5.0);
    cockpit_opaque_count_ = static_cast<std::uint32_t>(mesh.opaque.size());
    cockpit_glass_count_ = static_cast<std::uint32_t>(mesh.glass.size());
    const VkDeviceSize cbytes = (mesh.opaque.size() + mesh.glass.size()) * sizeof(CockpitVertex);
    cockpit_vertices_ =
        g.create_buffer(cbytes, VK_BUFFER_USAGE_VERTEX_BUFFER_BIT, true, "cockpit vertices");
    std::memcpy(cockpit_vertices_.mapped, mesh.opaque.data(),
                mesh.opaque.size() * sizeof(CockpitVertex));
    std::memcpy(static_cast<std::uint8_t*>(cockpit_vertices_.mapped) +
                    mesh.opaque.size() * sizeof(CockpitVertex),
                mesh.glass.data(), mesh.glass.size() * sizeof(CockpitVertex));

    // Pipelines.
    transmittance_pipe_ = create_compute_pipeline(g, "atmo_transmittance.comp", pipeline_layout_);
    multiscatter_pipe_ = create_compute_pipeline(g, "atmo_multiscatter.comp", pipeline_layout_);
    skyview_pipe_ = create_compute_pipeline(g, "atmo_skyview.comp", pipeline_layout_);
    aerial_pipe_ = create_compute_pipeline(g, "atmo_aerial.comp", pipeline_layout_);
    return transmittance_pipe_ != VK_NULL_HANDLE && multiscatter_pipe_ != VK_NULL_HANDLE &&
           skyview_pipe_ != VK_NULL_HANDLE && aerial_pipe_ != VK_NULL_HANDLE;
}

void Renderer::create_targets(std::uint32_t width, std::uint32_t height, std::uint32_t views) {
    destroy_targets();
    Gpu& g = *gpu_;
    ImageDesc c;
    c.format = VK_FORMAT_R16G16B16A16_SFLOAT;
    c.extent = {width, height, 1};
    c.layers = views;
    c.usage = VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_SAMPLED_BIT;
    c.view_type = VK_IMAGE_VIEW_TYPE_2D_ARRAY;
    hdr_ = g.create_image(c, "hdr colour");
    ImageDesc dd = c;
    dd.format = VK_FORMAT_D32_SFLOAT;
    dd.usage = VK_IMAGE_USAGE_DEPTH_STENCIL_ATTACHMENT_BIT;
    dd.aspect = VK_IMAGE_ASPECT_DEPTH_BIT;
    depth_ = g.create_image(dd, "depth");
    target_views_ = views;
    for (Frame& f : frames_) {
        f.set_written = false;
    }

    const std::uint32_t mask = (1U << views) - 1U;
    const auto destroy_pipe = [&](VkPipeline& p) {
        if (p != VK_NULL_HANDLE) {
            vkDestroyPipeline(g.device(), p, nullptr);
            p = VK_NULL_HANDLE;
        }
    };
    for (VkPipeline* p :
         {&sky_pipe_, &terrain_pipe_, &hud_pipe_, &cockpit_pipe_, &glass_pipe_, &tonemap_pipe_}) {
        destroy_pipe(*p);
    }
    GraphicsPipelineDesc sky;
    sky.vertex = "fullscreen.vert";
    sky.fragment = "sky.frag";
    sky.layout = pipeline_layout_;
    sky.cull = VK_CULL_MODE_NONE;
    sky.depth_write = false;
    sky.depth_compare = VK_COMPARE_OP_GREATER_OR_EQUAL;
    sky.color_formats = {VK_FORMAT_R16G16B16A16_SFLOAT};
    sky.depth_format = VK_FORMAT_D32_SFLOAT;
    sky.view_mask = mask;
    sky_pipe_ = create_graphics_pipeline(g, sky);

    GraphicsPipelineDesc terrain = sky;
    terrain.vertex = "terrain.vert";
    terrain.fragment = "terrain.frag";
    terrain.depth_write = true;
    terrain.depth_compare = VK_COMPARE_OP_GREATER;
    terrain.bindings = {{0, sizeof(TerrainRenderer::Vertex), VK_VERTEX_INPUT_RATE_VERTEX}};
    terrain.attributes = {{0, 0, VK_FORMAT_R32G32B32_SFLOAT, 0},
                          {1, 0, VK_FORMAT_R8G8B8A8_SNORM, 12},
                          {2, 0, VK_FORMAT_R16G16_UNORM, 16}};
    terrain_pipe_ = create_graphics_pipeline(g, terrain);

    GraphicsPipelineDesc hud = sky;
    hud.vertex = "hud.vert";
    hud.fragment = "hud.frag";
    hud.depth_test = false;
    hud.blend = GraphicsPipelineDesc::Blend::Additive;
    hud_pipe_ = create_graphics_pipeline(g, hud);

    GraphicsPipelineDesc cockpit = terrain;
    cockpit.vertex = "cockpit.vert";
    cockpit.fragment = "cockpit.frag";
    cockpit.bindings = {{0, sizeof(CockpitVertex), VK_VERTEX_INPUT_RATE_VERTEX}};
    cockpit.attributes = {{0, 0, VK_FORMAT_R32G32B32_SFLOAT, 0},
                          {1, 0, VK_FORMAT_R32G32B32_SFLOAT, 12},
                          {2, 0, VK_FORMAT_R8G8B8A8_UNORM, 24}};
    cockpit_pipe_ = create_graphics_pipeline(g, cockpit);
    GraphicsPipelineDesc glass = cockpit;
    glass.depth_write = false;
    glass.blend = GraphicsPipelineDesc::Blend::Alpha;
    glass_pipe_ = create_graphics_pipeline(g, glass);

    GraphicsPipelineDesc tone;
    tone.vertex = "fullscreen.vert";
    tone.fragment = "tonemap.frag";
    tone.layout = pipeline_layout_;
    tone.cull = VK_CULL_MODE_NONE;
    tone.depth_test = false;
    tone.depth_write = false;
    tone.color_formats = {swapchain_.format()};
    tonemap_pipe_ = create_graphics_pipeline(g, tone);
}

void Renderer::destroy_targets() {
    if (hdr_.image != VK_NULL_HANDLE || depth_.image != VK_NULL_HANDLE) {
        vkDeviceWaitIdle(gpu_->device());
    }
    gpu_->destroy(hdr_);
    gpu_->destroy(depth_);
}

void Renderer::write_descriptors(Frame& f) {
    DescriptorWriter w;
    w.buffer(0, VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER, f.uniforms)
        .image(1, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, transmittance_.view,
               VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL, linear_clamp_)
        .image(2, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, multiscatter_.view,
               VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL, linear_clamp_)
        .image(3, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, skyview_.view,
               VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL, linear_clamp_)
        .image(4, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, aerial_.view,
               VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL, linear_clamp_)
        .buffer(6, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, f.hud)
        .image(7, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, hdr_.view,
               VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL, linear_clamp_)
        .image(8, VK_DESCRIPTOR_TYPE_STORAGE_IMAGE, transmittance_.view, VK_IMAGE_LAYOUT_GENERAL)
        .image(9, VK_DESCRIPTOR_TYPE_STORAGE_IMAGE, multiscatter_.view, VK_IMAGE_LAYOUT_GENERAL)
        .image(10, VK_DESCRIPTOR_TYPE_STORAGE_IMAGE, skyview_.view, VK_IMAGE_LAYOUT_GENERAL)
        .image(11, VK_DESCRIPTOR_TYPE_STORAGE_IMAGE, aerial_.view, VK_IMAGE_LAYOUT_GENERAL);
    // Without terrain the albedo binding points at the sky view table: the
    // terrain pipeline is never bound then, but the descriptor must be valid.
    if (terrain_) {
        w.image(5, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, terrain_->albedo().view,
                VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL, terrain_sampler_);
    }
    w.write(gpu_->device(), f.set);
    f.set_written = true;
}

Renderer::~Renderer() {
    if (dev_.device() == VK_NULL_HANDLE) {
        return;
    }
    vkDeviceWaitIdle(dev_.device());
    if (imgui_ready_) {
        ImGui_ImplVulkan_Shutdown();
        ImGui_ImplSDL3_Shutdown();
    }
    if (ImGui::GetCurrentContext() != nullptr) {
        ImGui::DestroyContext();
    }
    const VkDevice d = dev_.device();
    terrain_.reset();
    for (VkPipeline p :
         {transmittance_pipe_, multiscatter_pipe_, skyview_pipe_, aerial_pipe_, sky_pipe_,
          terrain_pipe_, hud_pipe_, cockpit_pipe_, glass_pipe_, tonemap_pipe_}) {
        if (p != VK_NULL_HANDLE) {
            vkDestroyPipeline(d, p, nullptr);
        }
    }
    destroy_targets();
    for (Image* i : {&transmittance_, &multiscatter_, &skyview_, &aerial_}) {
        gpu_->destroy(*i);
    }
    gpu_->destroy(cockpit_vertices_);
    gpu_->destroy(shot_buffer_);
    for (VkSampler s : {linear_clamp_, terrain_sampler_}) {
        if (s != VK_NULL_HANDLE) {
            vkDestroySampler(d, s, nullptr);
        }
    }
    if (descriptor_pool_ != VK_NULL_HANDLE) {
        vkDestroyDescriptorPool(d, descriptor_pool_, nullptr);
    }
    if (pipeline_layout_ != VK_NULL_HANDLE) {
        vkDestroyPipelineLayout(d, pipeline_layout_, nullptr);
    }
    if (set_layout_ != VK_NULL_HANDLE) {
        vkDestroyDescriptorSetLayout(d, set_layout_, nullptr);
    }
    for (Frame& f : frames_) {
        gpu_->destroy(f.uniforms);
        gpu_->destroy(f.hud);
        gpu_->destroy(f.staging);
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
    if (!imgui_ready_) {
        return false;
    }
    ImGui_ImplSDL3_ProcessEvent(&event);
    const ImGuiIO& io = ImGui::GetIO();
    const bool keyboard = event.type == SDL_EVENT_KEY_DOWN || event.type == SDL_EVENT_KEY_UP ||
                          event.type == SDL_EVENT_TEXT_INPUT;
    return keyboard ? io.WantCaptureKeyboard : io.WantCaptureMouse;
}

bool Renderer::rebuild_swapchain() {
    std::uint32_t w = 0;
    std::uint32_t h = 0;
    window_.pixel_size(w, h);
    if (w == 0 || h == 0) {
        return false;  // minimised: try again next frame
    }
    const VkFormat before = swapchain_.format();
    if (!swapchain_.create(w, h)) {
        return false;
    }
    if (swapchain_.format() != before) {
        VIPER_LOG_WARN("render", "swapchain format changed on rebuild; UI pipeline may mismatch");
    }
    ImGui_ImplVulkan_SetMinImageCount(swapchain_.min_image_count());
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
    if (shot_slot_ == frame_index_) {
        finish_screenshot(frame_index_);
    }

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

    ImGui_ImplVulkan_NewFrame();
    ImGui_ImplSDL3_NewFrame();
    ImGui::NewFrame();
    frame_started_ = true;
    return true;
}

void Renderer::record_scene(Frame& f, const Scene& scene, Image& swap) {
    Gpu& g = *gpu_;
    const VkExtent2D ext = swapchain_.extent();
    const auto views =
        static_cast<std::uint32_t>(std::clamp<std::size_t>(scene.views.size(), 1, kMaxViews));
    if (hdr_.image == VK_NULL_HANDLE || hdr_.extent.width != ext.width ||
        hdr_.extent.height != ext.height || target_views_ != views) {
        create_targets(ext.width, ext.height, views);
    }
    if (!f.set_written) {
        write_descriptors(f);
    }
    const RenderSettings& rs = scene.settings;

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
    u.sun_illum = {1.0F, 1.0F, 1.0F, static_cast<float>(rs.exposure)};
    const double eye_h = std::max(sim::geo::to_geodetic(ref).height.si(), 1.0);
    u.atmo = {static_cast<float>(kBottomRadiusKm), static_cast<float>(kTopRadiusKm),
              static_cast<float>(kBottomRadiusKm + eye_h * 1e-3),
              static_cast<float>(kAerialRangeKm)};
    constexpr double kD2R = 3.14159265358979323846 / 180.0;
    u.hud_rect = {static_cast<float>(scene.hud_field[0] * kD2R),
                  static_cast<float>(scene.hud_field[1] * kD2R),
                  static_cast<float>(scene.hud_field[2] * kD2R),
                  static_cast<float>(scene.hud_field[3] * kD2R)};
    // HUD green, as radiance divided by the exposure so its brightness does
    // not follow the scene's.
    const auto hud_k = static_cast<float>(rs.hud_brightness / rs.exposure);
    u.hud_color = {0.25F * hud_k, 1.6F * hud_k, 0.45F * hud_k,
                   std::max(0.8F, static_cast<float>(ext.height) / 1080.0F)};
    u.params = {0.0F, static_cast<float>(views), static_cast<float>(rs.relief),
                static_cast<float>(rs.mie)};
    u.ground_albedo = {0.35F, 0.30F, 0.24F, 0.0F};
    std::memcpy(f.uniforms.mapped, &u, sizeof(u));

    const auto hud_count =
        static_cast<std::uint32_t>(std::min<std::size_t>(scene.hud.size(), kMaxHudSegments));
    auto* segs = static_cast<HudSegmentGpu*>(f.hud.mapped);
    for (std::uint32_t i = 0; i < hud_count; ++i) {
        const auto& [a, b] = scene.hud[i];
        segs[i] = {{a.x, a.y, a.z, 0.0F}, {b.x, b.y, b.z, 0.0F}};
    }

    if (terrain_) {
        terrain_->update(cull);
    }

    // --- passes --------------------------------------------------------------------------
    const VkPipelineLayout pl = pipeline_layout_;
    const VkDescriptorSet set = f.set;
    const auto bind = [pl, set](VkCommandBuffer cmd, VkPipelineBindPoint point) {
        vkCmdBindDescriptorSets(cmd, point, pl, 0, 1, &set, 0, nullptr);
    };
    if (terrain_) {
        graph_->add_pass("terrain upload", {}, [this, &f](PassContext& c) {
            VkDeviceSize offset = 0;
            terrain_->upload(c.cmd, f.staging, offset);
        });
    }
    if (tables_mie_ != rs.mie) {
        tables_mie_ = rs.mie;
        graph_->add_pass(
            "transmittance", {{&transmittance_, Use::StorageWrite}}, [this, bind](PassContext& c) {
                vkCmdBindPipeline(c.cmd, VK_PIPELINE_BIND_POINT_COMPUTE, transmittance_pipe_);
                bind(c.cmd, VK_PIPELINE_BIND_POINT_COMPUTE);
                vkCmdDispatch(c.cmd, groups(kTransmittanceSize.width, 8),
                              groups(kTransmittanceSize.height, 8), 1);
                c.dispatch_groups += 256;
            });
        graph_->add_pass(
            "multiple scattering",
            {{&transmittance_, Use::SampledCompute}, {&multiscatter_, Use::StorageWrite}},
            [this, bind](PassContext& c) {
                vkCmdBindPipeline(c.cmd, VK_PIPELINE_BIND_POINT_COMPUTE, multiscatter_pipe_);
                bind(c.cmd, VK_PIPELINE_BIND_POINT_COMPUTE);
                vkCmdDispatch(c.cmd, groups(kMultiscatterSize.width, 8),
                              groups(kMultiscatterSize.height, 8), 1);
                c.dispatch_groups += 16;
            });
    }
    graph_->add_pass(
        "sky view",
        {{&transmittance_, Use::SampledCompute},
         {&multiscatter_, Use::SampledCompute},
         {&skyview_, Use::StorageWrite}},
        [this, bind](PassContext& c) {
            vkCmdBindPipeline(c.cmd, VK_PIPELINE_BIND_POINT_COMPUTE, skyview_pipe_);
            bind(c.cmd, VK_PIPELINE_BIND_POINT_COMPUTE);
            vkCmdDispatch(c.cmd, groups(kSkyviewSize.width, 8), groups(kSkyviewSize.height, 8), 1);
            c.dispatch_groups +=
                std::uint64_t{groups(kSkyviewSize.width, 8)} * groups(kSkyviewSize.height, 8);
        });
    graph_->add_pass("aerial perspective",
                     {{&transmittance_, Use::SampledCompute},
                      {&multiscatter_, Use::SampledCompute},
                      {&aerial_, Use::StorageWrite}},
                     [this, bind, views](PassContext& c) {
                         vkCmdBindPipeline(c.cmd, VK_PIPELINE_BIND_POINT_COMPUTE, aerial_pipe_);
                         bind(c.cmd, VK_PIPELINE_BIND_POINT_COMPUTE);
                         vkCmdDispatch(c.cmd, groups(kAerialSize * views, 8),
                                       groups(kAerialSize, 8), 1);
                         c.dispatch_groups +=
                             std::uint64_t{groups(kAerialSize * views, 8)} * groups(kAerialSize, 8);
                     });

    const std::uint32_t view_mask = (1U << views) - 1U;
    const bool draw_cockpit = scene.cockpit;
    graph_->add_pass(
        "scene",
        {{&hdr_, Use::ColorWrite},
         {&depth_, Use::DepthWrite},
         {&transmittance_, Use::SampledGraphics},
         {&multiscatter_, Use::SampledGraphics},
         {&skyview_, Use::SampledGraphics},
         {&aerial_, Use::SampledGraphics}},
        [this, bind, ext, view_mask, ref, hud_count, draw_cockpit](PassContext& c) {
            VkRenderingAttachmentInfo color{};
            color.sType = VK_STRUCTURE_TYPE_RENDERING_ATTACHMENT_INFO;
            color.imageView = hdr_.view;
            color.imageLayout = VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL;
            color.loadOp = VK_ATTACHMENT_LOAD_OP_CLEAR;
            color.storeOp = VK_ATTACHMENT_STORE_OP_STORE;
            VkRenderingAttachmentInfo depth{};
            depth.sType = VK_STRUCTURE_TYPE_RENDERING_ATTACHMENT_INFO;
            depth.imageView = depth_.view;
            depth.imageLayout = VK_IMAGE_LAYOUT_DEPTH_ATTACHMENT_OPTIMAL;
            depth.loadOp = VK_ATTACHMENT_LOAD_OP_CLEAR;
            depth.storeOp = VK_ATTACHMENT_STORE_OP_DONT_CARE;
            depth.clearValue.depthStencil = {0.0F, 0};  // reverse-Z: 0 is infinitely far
            VkRenderingInfo ri{};
            ri.sType = VK_STRUCTURE_TYPE_RENDERING_INFO;
            ri.renderArea = {{0, 0}, ext};
            ri.layerCount = 1;
            ri.viewMask = view_mask;
            ri.colorAttachmentCount = 1;
            ri.pColorAttachments = &color;
            ri.pDepthAttachment = &depth;
            vkCmdBeginRendering(c.cmd, &ri);
            viewport_scissor(c.cmd, ext.width, ext.height);
            bind(c.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS);
            if (terrain_ && terrain_pipe_ != VK_NULL_HANDLE) {
                vkCmdBindPipeline(c.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, terrain_pipe_);
                terrain_->draw(c, pipeline_layout_, ref);
            }
            if (sky_pipe_ != VK_NULL_HANDLE) {
                vkCmdBindPipeline(c.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, sky_pipe_);
                vkCmdDraw(c.cmd, 3, 1, 0, 0);
                ++c.draws;
                c.triangles += 1;
            }
            if (hud_count > 0 && hud_pipe_ != VK_NULL_HANDLE) {
                vkCmdBindPipeline(c.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, hud_pipe_);
                vkCmdDraw(c.cmd, 6, hud_count, 0, 0);
                ++c.draws;
                c.triangles += 2ULL * hud_count;
            }
            if (draw_cockpit && cockpit_pipe_ != VK_NULL_HANDLE) {
                // After the HUD, so the canopy frame and the combiner posts
                // cover the symbols; the combiner glass is drawn last.
                const VkDeviceSize zero = 0;
                vkCmdBindPipeline(c.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, cockpit_pipe_);
                vkCmdBindVertexBuffers(c.cmd, 0, 1, &cockpit_vertices_.buffer, &zero);
                vkCmdDraw(c.cmd, cockpit_opaque_count_, 1, 0, 0);
                ++c.draws;
                c.triangles += cockpit_opaque_count_ / 3;
            }
            if (draw_cockpit && glass_pipe_ != VK_NULL_HANDLE && cockpit_glass_count_ > 0) {
                const VkDeviceSize zero = 0;
                vkCmdBindPipeline(c.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, glass_pipe_);
                vkCmdBindVertexBuffers(c.cmd, 0, 1, &cockpit_vertices_.buffer, &zero);
                vkCmdDraw(c.cmd, cockpit_glass_count_, 1, cockpit_opaque_count_, 0);
                ++c.draws;
                c.triangles += cockpit_glass_count_ / 3;
            }
            vkCmdEndRendering(c.cmd);
        });

    graph_->add_pass("tonemap", {{&hdr_, Use::SampledGraphics}, {&swap, Use::ColorWrite}},
                     [this, bind, ext, &swap](PassContext& c) {
                         VkRenderingAttachmentInfo color{};
                         color.sType = VK_STRUCTURE_TYPE_RENDERING_ATTACHMENT_INFO;
                         color.imageView = swap.view;
                         color.imageLayout = VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL;
                         color.loadOp = VK_ATTACHMENT_LOAD_OP_DONT_CARE;
                         color.storeOp = VK_ATTACHMENT_STORE_OP_STORE;
                         VkRenderingInfo ri{};
                         ri.sType = VK_STRUCTURE_TYPE_RENDERING_INFO;
                         ri.renderArea = {{0, 0}, ext};
                         ri.layerCount = 1;
                         ri.colorAttachmentCount = 1;
                         ri.pColorAttachments = &color;
                         vkCmdBeginRendering(c.cmd, &ri);
                         viewport_scissor(c.cmd, ext.width, ext.height);
                         vkCmdBindPipeline(c.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, tonemap_pipe_);
                         bind(c.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS);
                         const std::int32_t layer = 0;
                         vkCmdPushConstants(c.cmd, pipeline_layout_, VK_SHADER_STAGE_ALL, 0,
                                            sizeof(layer), &layer);
                         vkCmdDraw(c.cmd, 3, 1, 0, 0);
                         ++c.draws;
                         vkCmdEndRendering(c.cmd);
                     });
    (void)g;
}

void Renderer::end_frame(const Scene* scene, const std::array<float, 4>& clear_rgba) {
    VIPER_PROFILE_ZONE("render.end_frame");
    if (!frame_started_) {
        return;
    }
    frame_started_ = false;
    ImGui::Render();
    ImDrawData* draw = ImGui::GetDrawData();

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

    const bool have_scene = scene != nullptr && !scene->views.empty();
    if (have_scene) {
        record_scene(f, *scene, swap);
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

    // Screenshot: copy the tonemapped picture before the UI goes on top.
    if (!screenshot_request_.empty() && shot_slot_ == UINT32_MAX) {
        const VkDeviceSize bytes = VkDeviceSize{ext.width} * ext.height * 4;
        if (shot_buffer_.size < bytes) {
            gpu_->destroy(shot_buffer_);
            shot_buffer_ =
                gpu_->create_buffer(bytes, VK_BUFFER_USAGE_TRANSFER_DST_BIT, true, "screenshot");
        }
        if (shot_buffer_.buffer != VK_NULL_HANDLE && swapchain_.transfer_src()) {
            shot_path_ = screenshot_request_;
            shot_slot_ = frame_index_;
            shot_extent_ = ext;
            shot_format_ = swap.format;
            graph_->add_pass("screenshot", {{&swap, Use::TransferSrc}}, [&](PassContext& c) {
                VkBufferImageCopy r{};
                r.imageSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 0, 1};
                r.imageExtent = {ext.width, ext.height, 1};
                vkCmdCopyImageToBuffer(c.cmd, swap.image, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL,
                                       shot_buffer_.buffer, 1, &r);
            });
        } else {
            VIPER_LOG_ERROR("render", "screenshot not possible: swapchain cannot be copied");
        }
        screenshot_request_.clear();
    }

    graph_->add_pass("debug ui", {{&swap, Use::ColorWrite}}, [&](PassContext& c) {
        VkRenderingAttachmentInfo color{};
        color.sType = VK_STRUCTURE_TYPE_RENDERING_ATTACHMENT_INFO;
        color.imageView = swap.view;
        color.imageLayout = VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL;
        color.loadOp = VK_ATTACHMENT_LOAD_OP_LOAD;
        color.storeOp = VK_ATTACHMENT_STORE_OP_STORE;
        VkRenderingInfo ri{};
        ri.sType = VK_STRUCTURE_TYPE_RENDERING_INFO;
        ri.renderArea = {{0, 0}, ext};
        ri.layerCount = 1;
        ri.colorAttachmentCount = 1;
        ri.pColorAttachments = &color;
        vkCmdBeginRendering(c.cmd, &ri);
        ImGui_ImplVulkan_RenderDrawData(draw, c.cmd);
        vkCmdEndRendering(c.cmd);
    });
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
    const VkResult submitted = vkQueueSubmit2(dev_.queue(), 1, &si, f.in_flight);
    if (submitted != VK_SUCCESS) {
        VIPER_LOG_ERROR("render", "vkQueueSubmit2: {}", platform::vk_result_name(submitted));
    }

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
    } else if (presented != VK_SUCCESS) {
        VIPER_LOG_ERROR("render", "vkQueuePresentKHR: {}", platform::vk_result_name(presented));
    }
    frame_index_ = (frame_index_ + 1) % kFramesInFlight;
}

void Renderer::finish_screenshot(std::uint32_t slot) {
    (void)slot;
    const std::uint32_t w = shot_extent_.width;
    const std::uint32_t h = shot_extent_.height;
    std::vector<std::uint8_t> rgb(static_cast<std::size_t>(w) * h * 3);
    const auto* src = static_cast<const std::uint8_t*>(shot_buffer_.mapped);
    const bool bgra =
        shot_format_ == VK_FORMAT_B8G8R8A8_SRGB || shot_format_ == VK_FORMAT_B8G8R8A8_UNORM;
    for (std::size_t i = 0; i < static_cast<std::size_t>(w) * h; ++i) {
        rgb[i * 3 + 0] = src[i * 4 + (bgra ? 2 : 0)];
        rgb[i * 3 + 1] = src[i * 4 + 1];
        rgb[i * 3 + 2] = src[i * 4 + (bgra ? 0 : 2)];
    }
    std::ofstream out(shot_path_, std::ios::binary);
    const auto sink = [](void* ctx, void* data, int size) {
        static_cast<std::ofstream*>(ctx)->write(static_cast<const char*>(data), size);
    };
    const int ok =
        out ? stbi_write_png_to_func(sink, &out, static_cast<int>(w), static_cast<int>(h), 3,
                                     rgb.data(), static_cast<int>(w * 3))
            : 0;
    if (ok != 0 && out) {
        VIPER_LOG_INFO("render", "screenshot {} ({}x{})", shot_path_.string(), w, h);
    } else {
        VIPER_LOG_ERROR("render", "cannot write screenshot {}", shot_path_.string());
    }
    shot_slot_ = UINT32_MAX;
}

const std::vector<PassStats>& Renderer::pass_stats() const noexcept {
    return graph_->stats();
}

double Renderer::gpu_ms() const noexcept {
    return graph_->gpu_total_ms();
}

const TerrainStats* Renderer::terrain_stats() const noexcept {
    return terrain_ ? &terrain_->stats() : nullptr;
}

bool Renderer::terrain_idle() const {
    return !terrain_ || terrain_->idle();
}

std::uint64_t Renderer::gpu_memory_bytes() const noexcept {
    return gpu_->allocated_bytes();
}

}  // namespace viper::render
