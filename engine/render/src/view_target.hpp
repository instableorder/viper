// The scene target: an HDR colour and a depth image with one layer per
// view, drawn with multiview and then tonemapped to an output. Its size is
// independent of the output's (render scale), and a later VR path gives it
// the eye size and tonemaps each layer to its own swapchain image.
//
// With MSAA the scene is drawn into multisampled colour and depth images
// that are only needed during the pass (their contents are not stored);
// the colour samples are averaged into `color` at the end of the pass.
#pragma once

#include "context.hpp"

namespace viper::render {

struct ViewTarget {
    Image color;  // single-sampled: what later passes read
    Image depth;  // at the target's sample count
    Image msaa;   // multisampled colour, only with MSAA
    VkExtent2D extent{};
    TargetFormat format;

    [[nodiscard]] bool valid() const noexcept { return color.image != VK_NULL_HANDLE; }
    [[nodiscard]] bool multisampled() const noexcept {
        return format.samples != VK_SAMPLE_COUNT_1_BIT;
    }
};

// An invalid target (no images) if the GPU memory cannot be had.
[[nodiscard]] ViewTarget create_view_target(Gpu& gpu, VkExtent2D extent,
                                            const TargetFormat& format);
// Waits for the device to go idle first, so a target in use can be replaced.
void destroy_view_target(Gpu& gpu, ViewTarget& target);

}  // namespace viper::render
