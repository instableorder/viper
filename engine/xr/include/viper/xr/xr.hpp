// VR through OpenXR (DR-10): the headset's runtime (SteamVR, Monado), its
// Vulkan device, the session, one swapchain per eye and the frame loop.
//
// Two objects, because of the order things must be created and destroyed:
//
//   Runtime  the OpenXR instance and the headset (system). Made before the
//            Vulkan device, which it creates through XR_KHR_vulkan_enable2
//            (vulkan_hooks()), so the runtime gets the extensions it needs
//            and the GPU the headset is on. Outlives the Vulkan device.
//   Session  the session, the reference space and the eye swapchains. Made
//            after the renderer, destroyed before it and the device.
//
// The loader (libopenxr_loader.so.1, openxr_loader.dll) is opened at run time,
// so the app builds and runs without it; only --vr needs it.
//
// Frame loop on the render thread, once per display frame:
//
//   session.poll();                       // state changes, quit requests
//   if (session.running()) {
//       Frame f = session.wait_frame();   // blocks: paces the loop to the headset
//       if (f.should_render) { eye images = session.acquire(); draw with f.eyes }
//       session.end_frame(f);             // after the GPU work is submitted
//   }
//
// Poses are in the runtime's LOCAL space (seated: origin where the head was
// when the runtime last recentred; x right, y up, z back, metres).
#pragma once

#include <viper/platform/window.hpp>

#include <array>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace viper::xr {

struct Pose {
    std::array<double, 4> orientation{0.0, 0.0, 0.0, 1.0};  // quaternion x, y, z, w
    std::array<double, 3> position{};                       // metres
};

// Tangents of the half angles to each edge, all positive for a view that
// contains its forward axis (like render::Fov).
struct FovTan {
    double left = 1.0, right = 1.0, up = 1.0, down = 1.0;
};

struct EyeView {
    Pose pose;
    FovTan fov;
};

struct Frame {
    std::int64_t display_time = 0;  // XrTime, ns
    // The same instant on platform::monotonic_ns()'s clock: converted by the
    // runtime when it can (XR_KHR_convert_timespec_time, or the Win32
    // performance counter one), else estimated as one period after
    // xrWaitFrame returned. Sim state is interpolated for this time.
    std::uint64_t display_monotonic_ns = 0;
    std::int64_t period_ns = 0;  // as the runtime reports it (may differ from the real one)
    bool began = false;          // xrBeginFrame succeeded: end_frame() is due
    bool should_render = false;  // the runtime shows what is drawn this frame
    bool poses_valid = false;
    std::array<EyeView, 2> eyes{};
    // What end_frame() submits as the projection layer (the poses and fields
    // of view drawn with).
    std::array<EyeView, 2> drawn{};
};

// One eye's image for this frame, valid until end_frame().
struct EyeImage {
    VkImage image = VK_NULL_HANDLE;
    VkImageView view = VK_NULL_HANDLE;
    VkFormat format = VK_FORMAT_UNDEFINED;
    VkExtent2D extent{};
};

// A point on the z = -1 plane of an eye's view space (x right, y up): the
// tangents of its direction, like FovTan's.
struct TangentPoint {
    float x = 0.0F, y = 0.0F;
    friend constexpr bool operator==(const TangentPoint&, const TangentPoint&) noexcept = default;
};

// What the lenses never show of each eye's image (XR_KHR_visibility_mask), as
// a triangle list; empty without the extension. `revision` counts changes.
struct HiddenMesh {
    std::array<std::vector<TangentPoint>, 2> eyes;
    std::uint64_t revision = 0;
};

class Session;

class Runtime {
public:
    // Opens the loader, creates the instance and finds a head-mounted
    // display. Null (with the reason in the log) if any of that fails.
    [[nodiscard]] static std::unique_ptr<Runtime> create(bool debug);

    Runtime(const Runtime&) = delete;
    Runtime& operator=(const Runtime&) = delete;
    Runtime(Runtime&&) = delete;
    Runtime& operator=(Runtime&&) = delete;
    ~Runtime();

    // Hand to VulkanOptions::hooks: the Vulkan instance and device are
    // created through the runtime.
    [[nodiscard]] platform::VulkanHooks& vulkan_hooks() noexcept;

    [[nodiscard]] const std::string& runtime_name() const noexcept { return runtime_name_; }
    [[nodiscard]] const std::string& system_name() const noexcept { return system_name_; }

    struct Impl;

private:
    friend class Session;
    Runtime();
    std::unique_ptr<Impl> impl_;
    std::string runtime_name_;
    std::string system_name_;
};

class Session {
public:
    // A session on the device made through `runtime`'s hooks; null on failure.
    [[nodiscard]] static std::unique_ptr<Session> create(Runtime& runtime,
                                                         platform::VulkanDevice& device);

    Session(const Session&) = delete;
    Session& operator=(const Session&) = delete;
    Session(Session&&) = delete;
    Session& operator=(Session&&) = delete;
    ~Session();  // waits for the GPU, then destroys the swapchains and the session

    // Handle the runtime's events: begin or end the session as it asks.
    void poll();
    // The runtime wants frames (the headset shows this app or is about to).
    [[nodiscard]] bool running() const noexcept;
    // The headset shows this app and has input focus.
    [[nodiscard]] bool focused() const noexcept;
    // The runtime is going away or asked the app to quit (session exiting or lost).
    [[nodiscard]] bool exit_requested() const noexcept;

    // xrWaitFrame (blocks until it is time to start the next frame),
    // xrBeginFrame and the eye poses for the predicted display time.
    [[nodiscard]] Frame wait_frame();
    // Both eyes' images for this frame (acquired and waited on). Empty
    // on failure.
    [[nodiscard]] std::vector<EyeImage> acquire();
    // Release the images (call after submitting the GPU work that draws
    // them) and end the frame: the projection layer if images were acquired.
    void end_frame(const Frame& frame);

    // Fetched with the session, and again by poll() when the runtime changes it.
    [[nodiscard]] const HiddenMesh& hidden_mesh() const noexcept;

    [[nodiscard]] VkExtent2D eye_extent() const noexcept;
    [[nodiscard]] VkFormat format() const noexcept;

    struct Impl;

private:
    Session();
    std::unique_ptr<Impl> impl_;
};

}  // namespace viper::xr
