// The renderer (M5, DR-10): a render graph that draws a Scene of views,
// terrain streamed from the baked theatre, a physically based sky, the
// placeholder cockpit and the collimated HUD; then tonemaps to the
// swapchain and draws the Dear ImGui debug UI on top.
//
// Views (R1): the main view is the pilot's: one camera for the flat screen,
// or two for VR, drawn in one pass with multiview into a two-layer scene
// target, then tonemapped into each eye's image (EyeOutput, from the OpenXR
// swapchains); the window then mirrors the left eye. Further views
// (Scene::extra_views: displays, a targeting pod, mirrors) each have their
// own target, feature list, quality and refresh rate, and are drawn into an
// image of their own that the UI can show (view_texture). The frame does
// the work shared by all views once, then each view's passes. Positions
// reach the GPU relative to each view's first eye (camera-relative, DR-03)
// and depth is reverse-Z with an infinite far plane.
//
// The renderer only reads: what it shows comes from presentation snapshots
// and the console, never from writing sim state (DR-02).
#pragma once

#include <viper/core/log.hpp>
#include <viper/platform/window.hpp>
#include <viper/render/clouds.hpp>
#include <viper/render/clouds_weather.hpp>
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
namespace viper::asset {
struct Model;
}
namespace Rml {
class RenderInterface;
}
namespace viper::render::stress {
class StressContent;
}

namespace viper::render {

struct RendererOptions {
    std::filesystem::path theatre;  // empty: no terrain
    // Where compiled pipelines are kept between runs (empty: not kept).
    std::filesystem::path pipeline_cache_dir;
    TerrainOptions terrain;
    // In VR the window only mirrors the left eye; false skips acquiring a
    // window image (and the mirror) entirely, so nothing in the headset
    // frame waits on the window. Ignored on the flat screen.
    bool mirror = true;
};

// What the window shows: the picture, or a debug view of the scene target
// in false colour (console: render view NAME). Photos is the picture with the
// terrain tinted by the imagery it samples (terrain.frag). Rays and Waiting show what the clouds'
// rays do, and what that costs the card (shaders/clouds_rays.frag).
// Lines and TriangleSize show the triangles of the meshes (shaders/triangles.glsl): red ones are a
// pixel or less, green ones 128 and more.
enum class DebugView : std::uint8_t {
    Final,
    Depth,
    Velocity,
    Luminance,
    Photos,
    Rays,
    Waiting,
    Lines,
    TriangleSize
};
[[nodiscard]] constexpr bool shows_triangles(DebugView v) noexcept {
    return v == DebugView::Lines || v == DebugView::TriangleSize;
}
// Whether it is drawn over the scene and shown like the picture.
[[nodiscard]] constexpr bool shown_as_picture(DebugView v) noexcept {
    return v == DebugView::Photos || v == DebugView::Rays || v == DebugView::Waiting ||
           shows_triangles(v);
}
[[nodiscard]] std::string_view debug_view_name(DebugView v) noexcept;
[[nodiscard]] std::optional<DebugView> parse_debug_view(std::string_view name) noexcept;

struct SceneView {
    sim::Vec3 eye{};    // ECEF
    Mat3d ecef_to_cam;  // rows: camera x (right), y (down), z (forward) in ECEF
    Fov fov;
};

// What a view draws (Feature::bit, src/feature.hpp).
using FeatureMask = std::uint32_t;
namespace features {
inline constexpr FeatureMask kTerrain = 1U << 0;
inline constexpr FeatureMask kSky = 1U << 1;
inline constexpr FeatureMask kCockpit = 1U << 2;
inline constexpr FeatureMask kHud = 1U << 3;  // the main view only
inline constexpr FeatureMask kModels = 1U << 4;
inline constexpr FeatureMask kDisplays = 1U << 5;  // cockpit display images (Scene::displays)
inline constexpr FeatureMask kStress = 1U << 6;    // the stress scene (add_stress_scene)
inline constexpr FeatureMask kClouds = 1U << 7;    // the clouds (set_sky)
inline constexpr FeatureMask kEyeMask = 1U << 8;   // set_eye_mask; the VR main view only
inline constexpr FeatureMask kFires = 1U << 9;     // fires on the ground (Scene::fires)
inline constexpr FeatureMask kAll = ~0U;
}  // namespace features

// A view beyond the main one: a camera drawn into an image of its own
// (shown by the UI, later on a cockpit display), with only the features it
// names, at a lower resolution and a lower rate if it says so. The haze
// volume and sky tables are the main view's: views are expected near the
// pilot's eye (mirrors, displays of the jet's own sensors).
struct ViewSpec {
    std::string name;  // stable: the view's target, image and texture are kept by name
    SceneView camera;
    FeatureMask features = features::kTerrain | features::kSky;
    VkExtent2D size{480, 270};  // output image, pixels
    double quality = 1.0;       // scene target size relative to the output (render scale)
    double rate_hz = 0.0;       // 0: every frame; else at most this often (keeps its picture)
};

// Settings a pilot or developer may change at run time (console `render`).
struct RenderSettings {
    double fixed_ev100 = 0.0;            // exposure value; 0: automatic exposure
    double exposure_compensation = 0.0;  // EV added to the automatic exposure; + is brighter
    double relief = 0.6;  // share of terrain relief lighting (imagery has its own shading)
    double mie = 1.0;     // aerosol (haze) density scale
    double hud_brightness = 1.0;
    double display_brightness = 1.0;  // scales every DisplayPicture::luminance
    double near_plane = 0.05;         // m
    double render_scale = 1.0;        // scene target size / window size (0.25..2)
    // Both eyes only: how far from the middle of the view to its edge, by angle, all is as fine as
    // it can be; beyond that blocks of pixels are shaded at once (EdgeRate). 1: nowhere.
    double sharp_to = 1.0;
    std::uint32_t msaa = 4;  // samples per pixel in the scene pass (1 = off; 2, 4, 8)
    DebugView debug_view = DebugView::Final;
    bool velocity = false;            // keep a velocity target (on by itself for the velocity view)
    bool exposure_at_once = false;    // the automatic exposure does not take its time: for pictures
    double terrain_lod_pixels = 3.0;  // TerrainOptions::lod_pixels for this frame
    TerrainMesh terrain_mesh = TerrainMesh::Adaptive;
    double terrain_mesh_pixels = 1.0;  // the error on screen a coarser mesh may have
    // The stress scene's distance knob: instanced meshes (the trees) beyond this
    // are culled and shrink away over the last stress_fade_fraction of it
    // (m; 0: no limit). Reported in StressStats and the bench row.
    double stress_tree_distance_m = 5000.0;
    double stress_fade_fraction = 0.2;
    // Buildings and ribbons of the stress scene smaller than this on screen (pixels,
    // stress::Instance::size) are not drawn (0: draw all).
    double stress_min_pixels = 0.5;
    // Trees of the stress scene shorter than this on screen (pixels) are drawn with
    // the simple crown (0: none).
    double stress_tree_far_pixels = 8.0;
    // The GPU counts triangles and shaded pixels (Renderer::draw_counts).
    bool count_triangles = false;
    // Sun shadows of the stress scene's buildings (and, with trees, its trees) on the
    // terrain and the scene's own surfaces (stress_shadow.hpp). Off: nothing changes.
    bool stress_shadows = false;
    bool stress_shadow_trees = false;
    bool stress_shadow_freeze = false;  // draw the maps once, then keep them
    // Low buildings far off cast only near the main view (stress::kSunViewLevel); kept
    // (frozen) maps are always drawn all around.
    bool stress_shadow_view_cull = true;
    double stress_shadow_strength = 0.75;   // on the photo terrain; on objects always 1
    double stress_shadow_far_texels = 1.0;  // stress::SunMapsInput::far_texels
    // Texels of a map's side and the number of levels: read when the maps are first made.
    std::uint32_t stress_shadow_size = 2048;
    std::uint32_t stress_shadow_levels = 6;
    // The clouds of a sky (Renderer::set_sky): drawn or not (off: no pass), the quality, the march
    // image's scale (0: the quality's; in a view with several cameras a resolution by angle,
    // clouds::march_extent_by_angle) and how often a ray looks at most (0: the quality's).
    bool clouds_on = true;
    clouds::Quality clouds_quality = clouds::Quality::Target;
    double clouds_march_scale = 0.0;
    std::uint32_t clouds_steps = 0;
    // In place of the quality's numbers, to try others.
    std::optional<clouds::QualityNumbers> clouds_tuned;
    clouds::Look clouds_look;
    // Share of far clouds taken from the last frames, 0 (none) to 0.98: against shimmer.
    double clouds_keep = 0.9;
    // Far clouds marched once for all eyes, a ninth of them in each frame (settings from high
    // down).
    bool clouds_far_view = true;
    bool fires_on = true;  // Scene::fires drawn or not (off: no pass)
};

// The sun maps of the stress scene as the last frame used them (StressStats::shadows).
struct StressShadowStats {
    bool enabled = false;  // the rest is only meaningful when true
    bool trees = false;
    bool freeze = false;
    std::uint32_t size = 0;
    std::uint32_t levels = 0;
    double strength = 0.0;
    double far_texels = 0.0;
    bool view_cull = false;
    double sun_elevation_deg = 0.0;
    bool d32 = false;  // D32 where the GPU cannot filter D16
    // Casters drawn per level, from a frame or two ago (or from when the maps froze).
    std::array<std::uint32_t, 6> blocks{};  // of buildings
    std::array<std::uint32_t, 6> trees_drawn{};
};

// What the stress scene holds and what its cull kept (Renderer::stress_stats).
struct StressStats {
    std::uint32_t blocks_total = 0;       // loaded: blocks of buildings and ribbons (stress::Block)
    std::uint32_t instanced_total = 0;    //   and instances of instanced meshes (trees)
    std::uint32_t blocks_visible = 0;     // kept by the cull, from a frame or two ago
    std::uint32_t instanced_visible = 0;  //   (valid once frames have gone by)
    std::uint32_t instanced_far = 0;      //   of those, drawn with their far mesh
    double tree_distance_m = 0.0;         // the distance limit in use
    double tree_far_pixels = 0.0;         // the far mesh's size limit in use
    double min_pixels = 0.0;              // the size limit in use
    bool indirect_count = false;          // drawn with vkCmdDrawIndexedIndirectCount
    std::uint64_t checked_frames = 0;     // verify mode: frames compared with the CPU cull
    std::uint64_t mismatched_frames = 0;  //   and those that differed by more than rounding
    StressShadowStats shadows;
};

// A model loaded with Renderer::add_model().
using ModelId = std::uint32_t;

// Motion of one hinge_ or slide_ node of a model (asset::NodeRole): radians
// about, or metres along, the node's asset::kMotionAxis.
struct ModelPose {
    std::uint32_t node = 0;
    float value = 0.0F;
};

// One model drawn in the world: its origin (the flight-model reference
// point for aircraft) and attitude.
struct ModelInstance {
    ModelId model = 0;
    sim::Vec3 position{};  // ECEF
    Mat3d body_to_ecef;    // rotation, model body axes -> ECEF
    std::vector<ModelPose> poses;
};

// Something that burns on the ground, and the smoke that rises from it (src/fire_pass.hpp).
struct GroundFire {
    sim::Vec3 position{};  // ECEF, on the ground
    double width = 20.0;   // m, of what burns; a wide fire's smoke rises higher and more steeply
    double soot = 1.0;     // 0: pale smoke, as of brush .. 1: black, as of fuel
    sim::Vec3 wind{};      // at the fire, m/s (ECEF axes)
};

// One line of a cockpit display's picture, in the picture's own units
// (DisplayPicture::extent), from the top-left corner: x right, y down.
struct DisplayLine {
    float2 a, b;
    float3 colour{0.0F, 1.0F, 0.0F};  // linear; 1 is the display's full luminance
};

// A cockpit display (MFD, DED): 2D lines drawn each frame into an image of
// its own, which the cockpit shows on its screens: the placeholder
// cockpit's (mfd_l, mfd_r, ded) and every model node named disp_<name>,
// over the node's uv (0,0 top-left .. 1,1 bottom-right). The picture fills
// the image; the image is kept by name while the scene has it.
struct DisplayPicture {
    std::string name;
    VkExtent2D pixels{512, 512};  // the image's size
    float2 extent{1.0F, 1.0F};    // the line units across and down the whole image
    float line_px = 1.5F;         // line width, pixels of the image
    float luminance = 200.0F;     // cd/m2 of a colour of 1, times display_brightness
    std::vector<DisplayLine> lines;
};

struct Scene {
    std::vector<SceneView> views;      // one for the flat screen
    sim::Vec3 sun_dir{0.0, 0.0, 1.0};  // ECEF unit vector
    // How far the wind has carried the clouds over the ground, east and north (m;
    // clouds::field_eye).
    std::array<double, 2> cloud_drift{};
    // Of the middle of the main view's eyes above the ground, m, for the stress
    // scene's sun maps; unknown: its height above the scene's anchor plane.
    std::optional<double> height_agl_m;
    // The aircraft, for the cockpit and the HUD.
    bool cockpit = false;
    // Draw the code placeholder cockpit (with cockpit). Off when a cockpit
    // model is in Scene::models: its glass_hud then carries the HUD's mask.
    bool cockpit_placeholder = true;
    Mat3d body_to_ecef;                          // rotation, body axes -> ECEF
    sim::Vec3 design_eye{};                      // ECEF of the cockpit's design eye point
    std::vector<std::pair<float3, float3>> hud;  // segments, unit directions in body axes
    std::array<double, 4> hud_field{-15.0, 15.0, -15.0, 5.0};  // az min/max, el min/max (deg)
    std::vector<ModelInstance> models;     // views draw them with features::kModels
    std::vector<GroundFire> fires;         // and these with features::kFires
    double seconds = 0.0;                  // of the sim, for what moves by itself (fires)
    std::vector<DisplayPicture> displays;  // drawn once a frame, before the views
    RenderSettings settings;
    std::vector<ViewSpec> extra_views;  // drawn after the main view, each into its own image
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

struct ViewState;  // renderer.cpp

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

    // RmlUi's render interface for the product UI (menus, settings), or
    // null if it could not start. What a Rml::Context renders between
    // begin_frame() and end_frame() is drawn on the window, above the HUD
    // and below the debug UI. Shut RmlUi down before the renderer goes.
    [[nodiscard]] Rml::RenderInterface* ui_render_interface() noexcept;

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

    // Upload a model (asset/model.hpp) for Scene::models: geometry,
    // materials and textures, waited for (load time only). Empty (logged)
    // if it cannot be uploaded. `name` is for logs and GPU debuggers.
    [[nodiscard]] std::optional<ModelId> add_model(const asset::Model& model,
                                                   std::string_view name);
    // Free a model once the frames in flight are done with it.
    void remove_model(ModelId id);

    // The hidden-area mask of the headset's eyes (viper/render/eye_mask.hpp):
    // nothing is shaded under it in the VR main view. Empty spans: no mask.
    void set_eye_mask(std::span<const float2> left, std::span<const float2> right);

    // The stress scene (features::kStress, draws in the main view): upload the
    // content, waited for (load time only), once. False (logged) if the GPU
    // cannot take it, e.g. it lacks the indirect draws the buildings
    // need. `verify` compares the GPU cull's counts with a CPU cull every frame.
    [[nodiscard]] bool add_stress_scene(const stress::StressContent& content, bool verify);
    [[nodiscard]] const StressStats* stress_stats() const noexcept;

    // The clouds over the scene (features::kClouds, the main view): makes the field of this sky,
    // and drops that of the last one. Takes up to a second and waits for the GPU: a hitch in
    // flight. False (logged) if the GPU cannot take it. Between frames only. Settings:
    // RenderSettings::clouds_*.
    [[nodiscard]] bool set_sky(const clouds::Weather& sky,
                               std::vector<clouds::Place> places =
                                   {});  // The weather has gone on: other numbers for the same
                                         // places of a sky that lies around the aircraft
    // (clouds::Weather::around). Clouds and air follow within a minute or two, without a hitch.
    void set_places(std::vector<clouds::Place> places);
    // Null before the first.
    [[nodiscard]] const clouds::Weather* sky() const noexcept;
    // Its light and the far view are made: it stays as it is while nothing moves.
    [[nodiscard]] bool sky_settled() const noexcept;
    // The march image size of the last view whose cloud images were made (empty when
    // there are no clouds).
    [[nodiscard]] std::optional<VkExtent2D> clouds_march_extent() const noexcept;
    // What the clouds' rays did some frames ago; empty unless a debug view shows them.
    [[nodiscard]] std::span<const clouds::RayCounts> cloud_rays() const noexcept;

    // Write the next frame (without the debug UI) to a PNG file once the GPU
    // has finished it. `about`: text that goes into the file (asset::png_text, "viper").
    void request_screenshot(const std::filesystem::path& png, std::string_view about = {});
    // Until that frame is submitted; it may be a later one, if a file is still being written.
    [[nodiscard]] bool screenshot_due() const noexcept;
    // Until the file is complete.
    [[nodiscard]] bool screenshot_pending() const noexcept;
    // The same for an extra view's picture (the next time it is drawn).
    void request_view_screenshot(std::string_view view, const std::filesystem::path& png);

    [[nodiscard]] std::uint32_t width() const noexcept { return swapchain_.extent().width; }
    [[nodiscard]] std::uint32_t height() const noexcept { return swapchain_.extent().height; }
    // True if the window's swapchain presents with vsync (FIFO). A bench run
    // asks for mailbox or immediate; this says what the run actually got.
    [[nodiscard]] bool swapchain_vsync() const noexcept {
        return swapchain_.present_mode() == VK_PRESENT_MODE_FIFO_KHR;
    }
    [[nodiscard]] std::uint64_t swapchain_rebuilds() const noexcept { return rebuilds_; }
    // Times the scene pipelines were built (once, plus once per MSAA or
    // view-count change; a resize builds none).
    [[nodiscard]] std::uint64_t pipeline_builds() const noexcept { return pipeline_builds_; }
    [[nodiscard]] const std::vector<PassStats>& pass_stats() const noexcept;
    // What the GPU counted in the main view's scene and the city's sun maps; empty unless
    // RenderSettings::count_triangles.
    [[nodiscard]] const std::vector<DrawCounts>& draw_counts() const noexcept;
    // Frames whose GPU timestamps were not ready: their pass times are 0, so
    // a benchmark row carrying a non-zero count is skewed.
    [[nodiscard]] std::uint64_t untimed_frames() const noexcept {
        return graph_ ? graph_->untimed_frames() : 0;
    }
    // The last frame's passes in order, each with its images and their use.
    [[nodiscard]] const std::vector<std::string>& pass_list() const;
    [[nodiscard]] double gpu_ms() const noexcept;
    // The last read frame's first-to-last timestamp span, unsmoothed.
    [[nodiscard]] double gpu_span_ms() const noexcept;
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
    // An extra view's image as a Dear ImGui texture (ImTextureID), 0 if no
    // such view was drawn yet. Valid until the view leaves the scene.
    [[nodiscard]] std::uint64_t view_texture(std::string_view name) const;
    // Views drawn in the last frame (the main view first).
    [[nodiscard]] std::uint32_t views_drawn() const noexcept { return views_drawn_; }

private:
    struct Frame {
        VkCommandPool pool = VK_NULL_HANDLE;
        VkCommandBuffer cmd = VK_NULL_HANDLE;
        VkFence in_flight = VK_NULL_HANDLE;
        VkSemaphore image_acquired = VK_NULL_HANDLE;
    };
    struct Modules;  // the feature modules (renderer.cpp)

    bool create_frames();
    bool rebuild_swapchain();
    void fail(std::string_view what);
    // Wait for the frames in flight other than the current one.
    void wait_other_frames();
    // `swap`: the window's image this frame, or null (VR without one).
    void record_scene(const Scene& scene, Image* swap, std::span<const EyeOutput> eyes);
    [[nodiscard]] bool create_output_pipelines(VkFormat format);
    [[nodiscard]] bool create_view_sets(ViewState& v);
    // The shade of clouds into sets no frame in flight uses.
    void bind_cloud_shade(std::span<const VkDescriptorSet> sets) const;
    void retire_target(ViewState& v);
    void retire_view(ViewState& v);
    void add_view_passes(ViewState& v, FeatureMask mask, std::string_view name);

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
    std::uint32_t views_drawn_ = 0;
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
