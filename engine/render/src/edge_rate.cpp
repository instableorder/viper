#include "edge_rate.hpp"

#include <viper/core/log.hpp>

#include <algorithm>
#include <cmath>
#include <cstring>

namespace viper::render {

std::uint8_t edge_rate_at(double x, double y, double edge, double sharp) noexcept {
    constexpr double kRing = 0.12;  // where only half as many are shaded, before it is a quarter
    const double out = std::atan(std::hypot(x, y)) / edge;
    if (out <= sharp) {
        return 0;
    }
    if (out <= sharp + kRing) {
        // Blocks along the way outwards: the lenses blur most that way.
        return std::abs(x) > std::abs(y) ? 4 : 1;
    }
    return 5;
}

void EdgeRate::update(VkExtent2D target, std::span<const Fov> eyes, double sharp, bool by_angle) {
    const std::uint32_t texel = gpu_.shading_rate_texel();
    on_ = sharp < 1.0 && texel > 0 && eyes.size() > 1 && target.width > 0;
    if (!on_) {
        return;
    }
    const auto same = [](const Fov& a, const Fov& b) {
        return a.left == b.left && a.right == b.right && a.up == b.up && a.down == b.down;
    };
    if (image_.image != VK_NULL_HANDLE && key_.target.width == target.width &&
        key_.target.height == target.height && key_.sharp == sharp &&
        std::equal(eyes.begin(), eyes.end(), key_.eyes.begin(), key_.eyes.end(), same)) {
        return;
    }
    key_ = {target, {eyes.begin(), eyes.end()}, sharp};
    gpu_.destroy_later(image_);
    ImageDesc desc;
    desc.format = VK_FORMAT_R8_UINT;
    desc.extent = {(target.width + texel - 1) / texel, (target.height + texel - 1) / texel, 1};
    desc.layers = static_cast<std::uint32_t>(eyes.size());
    desc.view_type = VK_IMAGE_VIEW_TYPE_2D_ARRAY;
    desc.usage =
        VK_IMAGE_USAGE_FRAGMENT_SHADING_RATE_ATTACHMENT_BIT_KHR | VK_IMAGE_USAGE_TRANSFER_DST_BIT;
    image_ = gpu_.create_image(desc, "edge rate");
    std::vector<std::uint8_t> rates;
    rates.reserve(std::size_t{desc.extent.width} * desc.extent.height * eyes.size());
    double edge = 0.0;  // the farthest an eye sees to any side
    for (const Fov& f : eyes) {
        edge = std::max(edge, std::atan(std::max({f.left, f.right, f.up, f.down})));
    }
    // The tangent at a texel, from -low at one end of the axis to high at the other.
    const auto tangent = [&](std::uint32_t i, std::uint32_t pixels, double low, double high) {
        const double at = std::min((i + 0.5) * texel / pixels, 1.0);
        return by_angle ? std::tan(std::lerp(-std::atan(low), std::atan(high), at))
                        : std::lerp(-low, high, at);
    };
    for (const Fov& f : eyes) {
        for (std::uint32_t j = 0; j < desc.extent.height; ++j) {
            const double y = tangent(j, target.height, f.up, f.down);
            for (std::uint32_t i = 0; i < desc.extent.width; ++i) {
                rates.push_back(
                    edge_rate_at(tangent(i, target.width, f.left, f.right), y, edge, sharp));
            }
        }
    }
    Buffer staging =
        gpu_.create_buffer(rates.size(), VK_BUFFER_USAGE_TRANSFER_SRC_BIT, true, "edge rate");
    if (image_.image == VK_NULL_HANDLE || staging.mapped == nullptr) {
        VIPER_LOG_ERROR("render",
                        "no room for the image of the shading rate: all is shaded finely");
        gpu_.destroy(staging);
        on_ = false;
        return;
    }
    std::memcpy(staging.mapped, rates.data(), rates.size());
    gpu_.submit_now([&](VkCommandBuffer cmd) {
        transition(cmd, image_, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, VK_PIPELINE_STAGE_2_COPY_BIT,
                   VK_ACCESS_2_TRANSFER_WRITE_BIT);
        VkBufferImageCopy copy{};
        copy.imageSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 0, desc.layers};
        copy.imageExtent = desc.extent;
        vkCmdCopyBufferToImage(cmd, staging.buffer, image_.image,
                               VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, 1, &copy);
        transition(cmd, image_, VK_IMAGE_LAYOUT_FRAGMENT_SHADING_RATE_ATTACHMENT_OPTIMAL_KHR,
                   VK_PIPELINE_STAGE_2_FRAGMENT_SHADING_RATE_ATTACHMENT_BIT_KHR,
                   VK_ACCESS_2_FRAGMENT_SHADING_RATE_ATTACHMENT_READ_BIT_KHR);
    });
    gpu_.destroy(staging);
    attachment_.sType = VK_STRUCTURE_TYPE_RENDERING_FRAGMENT_SHADING_RATE_ATTACHMENT_INFO_KHR;
    attachment_.imageView = image_.view;
    attachment_.imageLayout = VK_IMAGE_LAYOUT_FRAGMENT_SHADING_RATE_ATTACHMENT_OPTIMAL_KHR;
    attachment_.shadingRateAttachmentTexelSize = {texel, texel};
}

}  // namespace viper::render
