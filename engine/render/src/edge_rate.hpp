// Coarser shading towards the edge of a headset's view: there its lenses are at their worst and one
// hardly ever looks. The GPU shades blocks of 2 x 2 pixels at once (VK_KHR_fragment_shading_rate);
// edges of triangles stay as fine as they are. An image for both eyes says where.
#pragma once

#include <viper/render/edge_rate.hpp>
#include <viper/render/gpu.hpp>
#include <viper/render/math.hpp>

#include <span>
#include <vector>

namespace viper::render {

class EdgeRate {
public:
    explicit EdgeRate(Gpu& gpu) : gpu_(gpu) {}
    EdgeRate(const EdgeRate&) = delete;
    EdgeRate& operator=(const EdgeRate&) = delete;
    EdgeRate(EdgeRate&&) = delete;
    EdgeRate& operator=(EdgeRate&&) = delete;
    ~EdgeRate() { gpu_.destroy(image_); }

    // Before a frame is recorded. `target`: what is drawn into, a layer for each eye. `sharp`: how
    // far from the middle of the view to its edge, by angle, all is as fine as it can be, 1:
    // everywhere. `by_angle`: the target is even in angle, not in tangents
    // (shaders/clouds_upsample.h).
    void update(VkExtent2D target, std::span<const Fov> eyes, double sharp, bool by_angle);

    // For VkRenderingInfo::pNext, for passes into a target of that size.
    [[nodiscard]] const void* next() const noexcept { return on_ ? &attachment_ : nullptr; }

private:
    struct Key {
        VkExtent2D target{};
        std::vector<Fov> eyes;
        double sharp = 1.0;
    };
    Gpu& gpu_;
    Image image_;
    Key key_;
    bool on_ = false;
    VkRenderingFragmentShadingRateAttachmentInfoKHR attachment_{};
};

}  // namespace viper::render
