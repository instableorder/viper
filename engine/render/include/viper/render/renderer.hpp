// Frame loop and debug UI for the M2 window: clear to a colour, draw the
// Dear ImGui overlay (tuning console, profiler), present. The render graph
// with real views arrives in M5 (DR-10); this is its first, single pass.
//
// The renderer only reads: what it shows comes from presentation snapshots
// and the console, never from writing sim state (DR-02).
#pragma once

#include <viper/core/log.hpp>
#include <viper/platform/window.hpp>
#include <viper/sim/console.hpp>

#include <array>
#include <cstdint>
#include <memory>
#include <string>
#include <utility>
#include <vector>

union SDL_Event;

namespace viper::render {

class Renderer {
public:
    Renderer(platform::Window& window, platform::VulkanDevice& device);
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
    // Draw the UI built since begin_frame() over a clear colour and present.
    void end_frame(const std::array<float, 4>& clear_rgba);

    [[nodiscard]] std::uint32_t width() const noexcept { return swapchain_.extent().width; }
    [[nodiscard]] std::uint32_t height() const noexcept { return swapchain_.extent().height; }
    [[nodiscard]] std::uint64_t swapchain_rebuilds() const noexcept { return rebuilds_; }

private:
    static constexpr std::uint32_t kFramesInFlight = 2;

    struct Frame {
        VkCommandPool pool = VK_NULL_HANDLE;
        VkCommandBuffer cmd = VK_NULL_HANDLE;
        VkFence in_flight = VK_NULL_HANDLE;
        VkSemaphore image_acquired = VK_NULL_HANDLE;
    };

    bool rebuild_swapchain();

    platform::Window& window_;
    platform::VulkanDevice& dev_;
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
};

// The in-game tuning console and profiler overlay (Dear ImGui).
class DebugUi {
public:
    DebugUi(sim::Console& console, std::shared_ptr<core::RingSink> log_ring);

    void toggle_console() noexcept { console_open_ = !console_open_; }
    [[nodiscard]] bool console_open() const noexcept { return console_open_; }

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
    bool focus_input_ = false;
    bool scroll_to_bottom_ = false;
    int history_pos_ = -1;
};

}  // namespace viper::render
