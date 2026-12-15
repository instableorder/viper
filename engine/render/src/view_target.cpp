#include "view_target.hpp"

namespace viper::render {

ViewTarget create_view_target(Gpu& gpu, VkExtent2D extent, const TargetFormat& format) {
    ViewTarget t;
    t.extent = extent;
    t.format = format;
    ImageDesc c;
    c.format = format.color;
    c.extent = {extent.width, extent.height, 1};
    c.layers = format.views;
    c.usage = VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_SAMPLED_BIT;
    c.view_type = VK_IMAGE_VIEW_TYPE_2D_ARRAY;
    t.color = gpu.create_image(c, "hdr colour");
    const bool msaa = format.samples != VK_SAMPLE_COUNT_1_BIT;
    if (msaa) {
        ImageDesc m = c;
        m.samples = format.samples;
        m.usage = VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_TRANSIENT_ATTACHMENT_BIT;
        t.msaa = gpu.create_image(m, "hdr colour (msaa)");
    }
    ImageDesc d = c;
    d.format = format.depth;
    d.samples = format.samples;
    d.usage = VK_IMAGE_USAGE_DEPTH_STENCIL_ATTACHMENT_BIT;
    if (msaa) {
        d.usage |= VK_IMAGE_USAGE_TRANSIENT_ATTACHMENT_BIT;
    }
    d.aspect = VK_IMAGE_ASPECT_DEPTH_BIT;
    t.depth = gpu.create_image(d, "depth");
    if (t.color.image == VK_NULL_HANDLE || t.depth.image == VK_NULL_HANDLE ||
        (msaa && t.msaa.image == VK_NULL_HANDLE)) {
        destroy_view_target(gpu, t);
    }
    return t;
}

void destroy_view_target(Gpu& gpu, ViewTarget& target) {
    if (target.color.image != VK_NULL_HANDLE || target.depth.image != VK_NULL_HANDLE ||
        target.msaa.image != VK_NULL_HANDLE) {
        vkDeviceWaitIdle(gpu.device());
    }
    gpu.destroy(target.color);
    gpu.destroy(target.depth);
    gpu.destroy(target.msaa);
    target = {};
}

}  // namespace viper::render
