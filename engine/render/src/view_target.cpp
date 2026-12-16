#include "view_target.hpp"

namespace viper::render {

ViewTarget create_view_target(Gpu& gpu, VkExtent2D extent, const TargetFormat& format) {
    ViewTarget t;
    t.extent = extent;
    t.format = format;
    const bool msaa = format.samples != VK_SAMPLE_COUNT_1_BIT;
    ImageDesc c;
    c.format = format.color;
    c.extent = {extent.width, extent.height, 1};
    c.layers = format.views;
    c.usage = VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_SAMPLED_BIT;
    c.view_type = VK_IMAGE_VIEW_TYPE_2D_ARRAY;
    t.color = gpu.create_image(c, "hdr colour");
    bool ok = t.color.image != VK_NULL_HANDLE;
    if (msaa) {
        ImageDesc m = c;
        m.samples = format.samples;
        t.msaa = gpu.create_image(m, "hdr colour (msaa)");
        ok = ok && t.msaa.image != VK_NULL_HANDLE;
    }
    ImageDesc d = c;
    d.format = format.depth;
    d.samples = format.samples;
    d.aspect = VK_IMAGE_ASPECT_DEPTH_BIT;
    // Multisampled depth lives only during the scene pass; single-sampled
    // depth is kept for the passes after it.
    d.usage = VK_IMAGE_USAGE_DEPTH_STENCIL_ATTACHMENT_BIT |
              (msaa ? VK_IMAGE_USAGE_TRANSIENT_ATTACHMENT_BIT : VK_IMAGE_USAGE_SAMPLED_BIT);
    t.depth = gpu.create_image(d, msaa ? "depth (msaa)" : "depth");
    ok = ok && t.depth.image != VK_NULL_HANDLE;
    if (msaa) {
        ImageDesc r = d;
        r.samples = VK_SAMPLE_COUNT_1_BIT;
        r.usage = VK_IMAGE_USAGE_DEPTH_STENCIL_ATTACHMENT_BIT | VK_IMAGE_USAGE_SAMPLED_BIT;
        t.depth_resolved = gpu.create_image(r, "depth");
        ok = ok && t.depth_resolved.image != VK_NULL_HANDLE;
    }
    if (format.has_velocity()) {
        ImageDesc v = c;
        v.format = format.velocity;
        t.velocity = gpu.create_image(v, "velocity");
        ok = ok && t.velocity.image != VK_NULL_HANDLE;
        if (msaa) {
            v.samples = format.samples;
            t.velocity_msaa = gpu.create_image(v, "velocity (msaa)");
            ok = ok && t.velocity_msaa.image != VK_NULL_HANDLE;
        }
    }
    if (!ok) {
        destroy_view_target(gpu, t);
    }
    return t;
}

void destroy_view_target(Gpu& gpu, ViewTarget& target) {
    for (Image* i : {&target.color, &target.depth, &target.msaa, &target.depth_resolved,
                     &target.velocity, &target.velocity_msaa}) {
        gpu.destroy_later(*i);
    }
    target = {};
}

}  // namespace viper::render
