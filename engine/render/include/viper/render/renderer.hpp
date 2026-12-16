// The renderer (M5, DR-10): a render graph that draws a Scene of views,
// terrain streamed from the baked theatre, a physically based sky, the
// placeholder cockpit and the collimated HUD; then tonemaps to the
// swapchain and draws the Dear ImGui debug UI on top.
//
// Views: flat screen is one view; VR is two, drawn in one pass with
// multiview into a two-layer scene target, then tonemapped into each eye's
// image (EyeOutput, from the OpenXR swapchains); the window then mirrors the
// left eye. Positions reach the GPU relative to the first view's eye
// (camera-relative, DR-03) and depth is reverse-Z with an infinite far plane.
//
// The renderer only reads: what it shows comes from presentation snapshots
// and the console, never from writing sim state (DR-02).
#pragma once

#include <viper/core/log.hpp>
#include <viper/platform/window.hpp>
#include <viper/render/gpu.hpp>
#include <viper/render/graph.hpp>
#include <viper/render/math.hpp>
#include <viper/render/terrain_renderer.hpp>
#include <viper/sim/console.hpp>

#include <array>
#include <cstdint>
#include <filesystem>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

union SDL_Event;

namespace viper::render {

struct RendererOptions {
    std::filesystem::path theatre;  // empty: no terrain
    // Where compiled pipelines are kept between runs (empty: not kept).
    std::filesystem::path pipeline_cache_dir;
    TerrainOptions terrain;
};

// What the window shows: the picture, or a debug view of the scene target
// in false colour (console: render view NAME).
enum class DebugView : std::uint8_t { Final, Depth, Velocity, Luminance };
[[nodiscard]] std::string_view debug_view_name(DebugView v) noexcept;
[[nodiscard]] std::optional<DebugView> parse_debug_view(std::string_view name) noexcept;

struct SceneView {
    sim::Vec3 eye{};    // ECEF
    Mat3d ecef_to_cam;  // rows: camera x (right), y (down), z (forward) in ECEF
    Fov fov;
};

// Settings a pilot or developer may change at run time (console `render`).
struct RenderSettings {
    double fixed_ev100 = 0.0;            // exposure value; 0: automatic exposure
    double exposure_compensation = 0.0;  // EV added to the automatic exposure; + is brighter
    double relief = 0.6;  // share of terrain relief lighting (imagery has its own shading)
    double mie = 1.0;     // aerosol (haze) density scale
    double hud_brightness = 1.0;
    double near_plane = 0.05;   // m
    double render_scale = 1.0;  // scene target size / window size (0.25..2)
    std::uint32_t msaa = 4;     // samples per pixel in the scene pass (1 = off; 2, 4, 8)
    DebugView debug_view = DebugView::Final;
    bool velocity = false;  // keep a velocity target (on by itself for the velocity view)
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

// An image the renderer draws one view into: a VR eye's swapchain image
// (engine/xr), owned by the runtime. Its contents are replaced each frame;
// it is left in COLOR_ATTACHMENT_OPTIMAL layout, as OpenXR requires.
struct EyeOutput {
    VkImage image = VK_NULL_HANDLE;
    VkImageView view = VK_NULL_HANDLE;
    VkFormat format = VK_FORMAT_UNDEFINED;
    VkExtent2D extent{};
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

    // False if the renderer could not start, or stopped: a pipeline or a
    // render target could not be built (logged). The app should quit.
    [[nodiscard]] bool ok() const noexcept { return ok_; }

    // Feed an SDL event to the UI. Returns true if the UI wants this input.
    bool handle_event(const SDL_Event& event);
    // The window's drawable size changed: rebuild the swapchain before the next frame.
    void request_resize() noexcept { resize_pending_ = true; }

    // Start a frame. False when there is nothing to draw (minimised); then
    // skip the UI calls and end_frame() for this iteration.
    //
    // `headset`: the headset paces the loop (VR). The window must not block
    // it: if no window image is free right now, or the window is
    // minimised, the frame is drawn for the eyes only (never false then,
    // unless the renderer failed).
    bool begin_frame(bool headset = false);
    // Draw the scene (or clear to clear_rgba if there is none), the UI
    // built since begin_frame(), and present.
    //
    // With two `eyes` (and two views in the scene) the views are drawn into
    // the eye images, sized by the eyes' extent times the render scale, and
    // the window shows the left eye cropped to its shape. The GPU work is
    // submitted when this returns, so the eye images can be released.
    void end_frame(const Scene* scene, const std::array<float, 4>& clear_rgba = {0, 0, 0, 1},
                   std::span<const EyeOutput> eyes = {});

    // Write the next frame (without the debug UI) to a PNG file once the GPU
    // has finished it.
    void request_screenshot(const std::filesystem::path& png);
    [[nodiscard]] bool screenshot_pending() const noexcept;

    [[nodiscard]] std::uint32_t width() const noexcept { return swapchain_.extent().width; }
    [[nodiscard]] std::uint32_t height() const noexcept { return swapchain_.extent().height; }
    [[nodiscard]] std::uint64_t swapchain_rebuilds() const noexcept { return rebuilds_; }
    // Times the scene pipelines were built (once, plus once per MSAA or
    // view-count change; a resize builds none).
    [[nodiscard]] std::uint64_t pipeline_builds() const noexcept { return pipeline_builds_; }
    [[nodiscard]] const std::vector<PassStats>& pass_stats() const noexcept;
    // The last frame's passes in order, each with its images and their use.
    [[nodiscard]] const std::vector<std::string>& pass_list() const noexcept;
    [[nodiscard]] double gpu_ms() const noexcept;
    [[nodiscard]] const TerrainStats* terrain_stats() const noexcept;
    [[nodiscard]] bool terrain_idle() const;
    [[nodiscard]] std::uint64_t gpu_memory_bytes() const noexcept;
    // Device-local memory: ours, all in use, and the driver's budget.
    [[nodiscard]] MemoryBudget gpu_memory_budget() const noexcept;
    struct Exposure {
        double ev100 = 0.0;              // in use (a frame or two old)
        double average_luminance = 0.0;  // metered, cd/m2
    };
    [[nodiscard]] Exposure exposure() const noexcept;

private:
    struct Frame {
        VkCommandPool pool = VK_NULL_HANDLE;
        VkCommandBuffer cmd = VK_NULL_HANDLE;
        VkFence in_flight = VK_NULL_HANDLE;
        VkSemaphore image_acquired = VK_NULL_HANDLE;
        Buffer uniforms;
        VkDescriptorSet set = VK_NULL_HANDLE;  // frame set (set 0)
    };
    struct Modules;  // the feature modules (renderer.cpp)

    bool create_frames();
    bool rebuild_swapchain();
    void fail(std::string_view what);
    // Wait for the frames in flight other than the current one.
    void wait_other_frames();
    // `swap`: the window's image this frame, or null (VR without one).
    void record_scene(const Scene& scene, Image* swap, std::span<const EyeOutput> eyes);

    platform::Window& window_;
    platform::VulkanDevice& dev_;
    RendererOptions options_;
    platform::Swapchain swapchain_;
    std::unique_ptr<Gpu> gpu_;
    std::unique_ptr<RenderGraph> graph_;
    std::unique_ptr<Modules> m_;
    std::vector<Frame> frames_;
    std::uint32_t frame_index_ = 0;
    std::uint32_t image_index_ = 0;
    bool ok_ = false;
    bool resize_pending_ = false;
    bool frame_started_ = false;
    bool window_image_ = false;    // a window image was acquired for this frame
    std::array<Image, 2> eyes_{};  // this frame's eye images, as the render graph tracks them
    std::uint64_t rebuilds_ = 0;
    std::uint64_t pipeline_builds_ = 0;
    std::uint64_t last_frame_ns_ = 0;  // for the exposure's adaptation speed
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
