// The scene target: an HDR colour and a depth image with one layer per
// view, drawn with multiview and then tonemapped to an output. Its size is
// independent of the output's (render scale), and a later VR path gives it
// the eye size and tonemaps each layer to its own swapchain image.
#pragma once

#include "context.hpp"

namespace viper::render {

struct ViewTarget {
    Image color;
    Image depth;
    VkExtent2D extent{};
    TargetFormat format;

    [[nodiscard]] bool valid() const noexcept { return color.image != VK_NULL_HANDLE; }
};

// An invalid target (no images) if the GPU memory cannot be had.
[[nodiscard]] ViewTarget create_view_target(Gpu& gpu, VkExtent2D extent,
                                            const TargetFormat& format);
// Waits for the device to go idle first, so a target in use can be replaced.
void destroy_view_target(Gpu& gpu, ViewTarget& target);

}  // namespace viper::render
