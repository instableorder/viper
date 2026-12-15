// The renderer (M5, DR-10): a render graph that draws a Scene of views,
// terrain streamed from the baked theatre, a physically based sky, the
// placeholder cockpit and the collimated HUD; then tonemaps to the
// swapchain and draws the Dear ImGui debug UI on top.
//
// Views: flat screen is one view; VR (later) is two, drawn in one pass with
// multiview. Positions reach the GPU relative to the first view's eye
// (camera-relative, DR-03) and depth is reverse-Z with an infinite far plane.
//
// The renderer only reads: what it shows comes from presentation snapshots
// and the console, never from writing sim state (DR-02).
#pragma once

#include <viper/core/log.hpp>
#include <viper/platform/window.hpp>
#include <viper/render/cockpit.hpp>
#include <viper/render/gpu.hpp>
#include <viper/render/graph.hpp>
#include <viper/render/math.hpp>
#include <viper/render/terrain_renderer.hpp>
#include <viper/sim/console.hpp>

#include <array>
#include <cstdint>
#include <filesystem>
#include <memory>
#include <string>
#include <utility>
#include <vector>

union SDL_Event;

namespace viper::render {

struct RendererOptions {
    std::filesystem::path theatre;  // empty: no terrain
    TerrainOptions terrain;
};

struct SceneView {
    sim::Vec3 eye{};    // ECEF
    Mat3d ecef_to_cam;  // rows: camera x (right), y (down), z (forward) in ECEF
    Fov fov;
};

// Settings a pilot or developer may change at run time (console `render`).
struct RenderSettings {
    double exposure = 6.0;
    double relief = 0.6;  // share of terrain relief lighting (imagery has its own shading)
    double mie = 1.0;     // aerosol (haze) density scale
    double hud_brightness = 1.0;
    double near_plane = 0.05;  // m
};

struct Scene {
    std::vector<SceneView> views;      // one for the flat screen
    sim::Vec3 sun_dir{0.0, 0.0, 1.0};  // ECEF unit vector
    // The aircraft, for the cockpit and the HUD.
    bool cockpit = false;
    Mat3d body_to_ecef;                          // rotation, body axes -> ECEF
    sim::Vec3 design_eye{};                      // ECEF of the cockpit's design eye point
    std::vector<std::pair<float3, float3>> hud;  // segments, unit directions in body axes
    std::array<double, 4> hud_field{-15.0, 15.0, -15.0, 5.0};  // az min/max, el min/max (deg)
    RenderSettings settings;
};

class Renderer {
public:
    Renderer(platform::Window& window, platform::VulkanDevice& device,
             const RendererOptions& options = {});
    Renderer(const Renderer&) = delete;
    Renderer& operator=(const Renderer&) = delete;
    Renderer(Renderer&&) = delete;
    Renderer& operator=(Renderer&&) = delete;
    ~Renderer();

    [[nodiscard]] bool ok() const noexcept { return ok_; }

    // Feed an SDL event to the UI. Returns true if the UI wants this input.
    bool handle_event(const SDL_Event& event);
    // The window's drawable size changed: rebuild the swapchain before the next frame.
    void request_resize() noexcept { resize_pending_ = true; }

    // Start a frame. False when there is nothing to draw (minimised); then
    // skip the UI calls and end_frame() for this iteration.
    bool begin_frame();
    // Draw the scene (or clear to clear_rgba if there is none), the UI
    // built since begin_frame(), and present.
    void end_frame(const Scene* scene, const std::array<float, 4>& clear_rgba = {0, 0, 0, 1});

    // Write the next frame (without the debug UI) to a PNG file once the GPU
    // has finished it.
    void request_screenshot(const std::filesystem::path& png) { screenshot_request_ = png; }
    [[nodiscard]] bool screenshot_pending() const noexcept {
        return !screenshot_request_.empty() || shot_slot_ != UINT32_MAX;
    }

    [[nodiscard]] std::uint32_t width() const noexcept { return swapchain_.extent().width; }
    [[nodiscard]] std::uint32_t height() const noexcept { return swapchain_.extent().height; }
    [[nodiscard]] std::uint64_t swapchain_rebuilds() const noexcept { return rebuilds_; }
    [[nodiscard]] const std::vector<PassStats>& pass_stats() const noexcept;
    [[nodiscard]] double gpu_ms() const noexcept;
    [[nodiscard]] const TerrainStats* terrain_stats() const noexcept;
    [[nodiscard]] bool terrain_idle() const;
    [[nodiscard]] std::uint64_t gpu_memory_bytes() const noexcept;

private:
    static constexpr std::uint32_t kFramesInFlight = 2;
    static constexpr std::uint32_t kMaxViews = 2;
    static constexpr std::uint32_t kMaxHudSegments = 16384;
    static constexpr VkDeviceSize kStagingBytes = 24ull << 20;

    struct Frame {
        VkCommandPool pool = VK_NULL_HANDLE;
        VkCommandBuffer cmd = VK_NULL_HANDLE;
        VkFence in_flight = VK_NULL_HANDLE;
        VkSemaphore image_acquired = VK_NULL_HANDLE;
        Buffer uniforms;
        Buffer hud;
        Buffer staging;
        VkDescriptorSet set = VK_NULL_HANDLE;
        bool set_written = false;
    };

    bool rebuild_swapchain();
    bool create_scene_resources();
    void create_targets(std::uint32_t width, std::uint32_t height, std::uint32_t views);
    void destroy_targets();
    void write_descriptors(Frame& f);
    void finish_screenshot(std::uint32_t slot);
    void record_scene(Frame& f, const Scene& scene, Image& swap);

    platform::Window& window_;
    platform::VulkanDevice& dev_;
    std::unique_ptr<Gpu> gpu_;
    std::unique_ptr<RenderGraph> graph_;
    RendererOptions options_;
    platform::Swapchain swapchain_;
    std::array<Frame, kFramesInFlight> frames_{};
    std::uint32_t frame_index_ = 0;
    std::uint32_t image_index_ = 0;
    VkFormat color_format_ = VK_FORMAT_UNDEFINED;  // ImGui keeps a pointer to it
    bool ok_ = false;
    bool imgui_ready_ = false;
    bool resize_pending_ = false;
    bool frame_started_ = false;
    std::uint64_t rebuilds_ = 0;

    // Scene resources.
    VkDescriptorSetLayout set_layout_ = VK_NULL_HANDLE;
    VkPipelineLayout pipeline_layout_ = VK_NULL_HANDLE;
    VkDescriptorPool descriptor_pool_ = VK_NULL_HANDLE;
    VkSampler linear_clamp_ = VK_NULL_HANDLE;
    VkSampler terrain_sampler_ = VK_NULL_HANDLE;
    VkPipeline transmittance_pipe_ = VK_NULL_HANDLE;
    VkPipeline multiscatter_pipe_ = VK_NULL_HANDLE;
    VkPipeline skyview_pipe_ = VK_NULL_HANDLE;
    VkPipeline aerial_pipe_ = VK_NULL_HANDLE;
    VkPipeline sky_pipe_ = VK_NULL_HANDLE;
    VkPipeline terrain_pipe_ = VK_NULL_HANDLE;
    VkPipeline hud_pipe_ = VK_NULL_HANDLE;
    VkPipeline cockpit_pipe_ = VK_NULL_HANDLE;
    VkPipeline glass_pipe_ = VK_NULL_HANDLE;
    VkPipeline tonemap_pipe_ = VK_NULL_HANDLE;
    Image transmittance_;
    Image multiscatter_;
    Image skyview_;
    Image aerial_;
    Image hdr_;
    Image depth_;
    std::uint32_t target_views_ = 0;
    Buffer cockpit_vertices_;
    std::uint32_t cockpit_opaque_count_ = 0;
    std::uint32_t cockpit_glass_count_ = 0;
    std::unique_ptr<TerrainRenderer> terrain_;
    double tables_mie_ = -1.0;  // aerosol scale the static tables were built for

    // Screenshots.
    std::filesystem::path screenshot_request_;
    std::filesystem::path shot_path_;
    std::uint32_t shot_slot_ = UINT32_MAX;
    Buffer shot_buffer_;
    VkExtent2D shot_extent_{};
    VkFormat shot_format_ = VK_FORMAT_UNDEFINED;
};

// The in-game tuning console and profiler overlay (Dear ImGui).
class DebugUi {
public:
    DebugUi(sim::Console& console, std::shared_ptr<core::RingSink> log_ring);

    void toggle_console() noexcept { console_open_ = !console_open_; }
    [[nodiscard]] bool console_open() const noexcept { return console_open_; }
    void toggle_overlay() noexcept { overlay_open_ = !overlay_open_; }

    // Lines for the overlay: (label, value) pairs, drawn top-left.
    void draw(const std::vector<std::pair<std::string, std::string>>& overlay);

private:
    void draw_console();

    sim::Console& console_;
    std::shared_ptr<core::RingSink> ring_;
    std::vector<core::RingSink::Line> lines_;
    std::uint64_t seen_ = 0;
    std::array<char, 256> input_{};
    bool console_open_ = false;
    bool overlay_open_ = true;
    bool focus_input_ = false;
    bool scroll_to_bottom_ = false;
    int history_pos_ = -1;
};

}  // namespace viper::render
