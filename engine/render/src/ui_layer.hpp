// The Dear ImGui backends (SDL3 events, Vulkan drawing) for the debug UI,
// drawn last, on the output image.
#pragma once

#include <viper/platform/window.hpp>
#include <viper/render/gpu.hpp>
#include <viper/render/graph.hpp>

#include <cstdint>
#include <span>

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
    // Finish the UI built since new_frame() and draw it onto `output`;
    // `shown` are images the UI samples (views' pictures, add_texture).
    void add_pass(RenderGraph& graph, Image& output, VkExtent2D extent,
                  std::span<Image* const> shown = {});
    // An image (SHADER_READ_ONLY layout when drawn) as an ImTextureID.
    [[nodiscard]] std::uint64_t add_texture(VkImageView view);
    // Forget a texture once the frames in flight are done with it.
    void remove_texture_later(Gpu& gpu, std::uint64_t texture);
    // Finish the UI built since new_frame() without drawing it (no window
    // image this frame, while the headset sets the pace).
    void skip();

private:
    bool ok_ = false;
    bool sdl_ready_ = false;
    VkFormat color_format_ = VK_FORMAT_UNDEFINED;  // ImGui keeps a pointer to it
};

}  // namespace viper::render
