// The scene target: an HDR colour and a depth image with one layer per
// view, drawn with multiview and then tonemapped to an output. Its size is
// independent of the output's (render scale), and the VR path tonemaps each
// layer to its own eye image.
//
// With MSAA the scene is drawn into multisampled colour and depth images;
// the resolve pass (resolve_pass.hpp) averages the colour samples into
// `color`, and the scene pass itself resolves depth into `depth_resolved`
// (the nearest sample where the GPU can). resolved_depth() is what later
// passes read: clouds, haze on transparents, the depth handed to the VR
// runtime, upscalers, the debug views.
//
// The velocity target exists when the format asks for one: screen motion
// in pixels of what moves relative to the world, kVelocityNone elsewhere
// (the static world's motion follows from depth and the camera).
#pragma once

#include "context.hpp"

namespace viper::render {

struct ViewTarget {
    Image color;           // single-sampled: what later passes read
    Image depth;           // at the target's sample count
    Image msaa;            // multisampled colour, only with MSAA
    Image depth_resolved;  // single-sampled depth, only with MSAA
    Image velocity;        // single-sampled RG16F, only with a velocity format
    Image velocity_msaa;   // multisampled velocity, only with both
    VkExtent2D extent{};
    TargetFormat format;

    [[nodiscard]] bool valid() const noexcept { return color.image != VK_NULL_HANDLE; }
    [[nodiscard]] bool multisampled() const noexcept {
        return format.samples != VK_SAMPLE_COUNT_1_BIT;
    }
    // Single-sampled depth after the scene pass.
    [[nodiscard]] Image& resolved_depth() noexcept {
        return multisampled() ? depth_resolved : depth;
    }
    [[nodiscard]] const Image& resolved_depth() const noexcept {
        return multisampled() ? depth_resolved : depth;
    }
};

// An invalid target (no images) if the GPU memory cannot be had.
[[nodiscard]] ViewTarget create_view_target(Gpu& gpu, VkExtent2D extent,
                                            const TargetFormat& format);
// Destroyed once the frames in flight are done with it (Gpu::destroy_later).
void destroy_view_target(Gpu& gpu, ViewTarget& target);

}  // namespace viper::render
