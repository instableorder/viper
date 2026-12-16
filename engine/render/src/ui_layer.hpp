// The Dear ImGui backends (SDL3 events, Vulkan drawing) for the debug UI,
// drawn last, on the output image.
#pragma once

#include <viper/platform/window.hpp>
#include <viper/render/graph.hpp>

union SDL_Event;

namespace viper::render {

class UiLayer {
public:
    UiLayer(platform::Window& window, platform::VulkanDevice& device,
            const platform::Swapchain& swapchain);
    UiLayer(const UiLayer&) = delete;
    UiLayer& operator=(const UiLayer&) = delete;
    UiLayer(UiLayer&&) = delete;
    UiLayer& operator=(UiLayer&&) = delete;
    ~UiLayer();

    [[nodiscard]] bool ok() const noexcept { return ok_; }

    // True if the UI wants this input.
    bool handle_event(const SDL_Event& event);
    void swapchain_rebuilt(const platform::Swapchain& swapchain);
    void new_frame();
    // Finish the UI built since new_frame() and draw it onto `output`.
    void add_pass(RenderGraph& graph, Image& output, VkExtent2D extent);
    // Finish the UI built since new_frame() without drawing it (no window
    // image this frame, while the headset sets the pace).
    void skip();

private:
    bool ok_ = false;
    bool sdl_ready_ = false;
    VkFormat color_format_ = VK_FORMAT_UNDEFINED;  // ImGui keeps a pointer to it
};

}  // namespace viper::render
