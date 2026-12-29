#include "screenshot.hpp"

#include <viper/asset/png_text.hpp>
#include <viper/core/log.hpp>

#include <cstdint>
#include <fstream>
#include <stb_image_write.h>
#include <vector>

namespace viper::render {

Screenshot::~Screenshot() {
    if (writer_.joinable()) {
        writer_.join();
    }
    gpu_.destroy(buffer_);
}

void Screenshot::add_pass(RenderGraph& graph, Image& image, VkExtent2D extent, bool copyable,
                          std::uint32_t slot) {
    if (request_.empty() || busy()) {
        return;
    }
    const VkDeviceSize bytes = VkDeviceSize{extent.width} * extent.height * 4;
    if (buffer_.size < bytes) {
        gpu_.destroy(buffer_);
        buffer_ = gpu_.create_buffer(bytes, VK_BUFFER_USAGE_TRANSFER_DST_BIT, true, "screenshot");
    }
    if (buffer_.buffer == VK_NULL_HANDLE || !copyable) {
        VIPER_LOG_ERROR("render", "screenshot not possible: {}",
                        copyable ? "no buffer" : "swapchain cannot be copied");
        request_.clear();
        return;
    }
    path_ = request_;
    about_ = request_about_;
    request_.clear();
    slot_ = slot;
    extent_ = extent;
    format_ = image.format;
    graph.add_pass(
        "screenshot", {{&image, Use::TransferSrc}}, [this, &image, extent](PassContext& c) {
            VkBufferImageCopy r{};
            r.imageSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 0, 1};
            r.imageExtent = {extent.width, extent.height, 1};
            vkCmdCopyImageToBuffer(c.cmd, image.image, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL,
                                   buffer_.buffer, 1, &r);
        });
}

void Screenshot::finish(std::uint32_t slot) {
    if (slot_ != slot) {
        return;
    }
    if (writer_.joinable()) {
        writer_.join();  // done already: add_pass() waits for it before the next shot
    }
    writing_ = true;
    slot_ = UINT32_MAX;
    writer_ = std::thread{[this] {
        write();
        writing_ = false;
    }};
}

void Screenshot::write() const {
    const std::uint32_t w = extent_.width;
    const std::uint32_t h = extent_.height;
    std::vector<std::uint8_t> rgb(static_cast<std::size_t>(w) * h * 3);
    const auto* src = static_cast<const std::uint8_t*>(buffer_.mapped);
    const bool bgra = format_ == VK_FORMAT_B8G8R8A8_SRGB || format_ == VK_FORMAT_B8G8R8A8_UNORM;
    for (std::size_t i = 0; i < static_cast<std::size_t>(w) * h; ++i) {
        rgb[i * 3 + 0] = src[i * 4 + (bgra ? 2 : 0)];
        rgb[i * 3 + 1] = src[i * 4 + 1];
        rgb[i * 3 + 2] = src[i * 4 + (bgra ? 0 : 2)];
    }
    std::vector<std::uint8_t> file;
    const auto sink = [](void* ctx, void* data, int size) {
        const auto* bytes = static_cast<const std::uint8_t*>(data);
        static_cast<std::vector<std::uint8_t>*>(ctx)->assign(bytes, bytes + size);
    };
    const int ok = stbi_write_png_to_func(sink, &file, static_cast<int>(w), static_cast<int>(h), 3,
                                          rgb.data(), static_cast<int>(w * 3));
    if (ok != 0 && !about_.empty()) {
        const std::vector<std::uint8_t> about = asset::png_text_chunk("viper", about_);
        file.insert(file.begin() + asset::kPngHeaderBytes, about.begin(), about.end());
    }
    std::ofstream out(path_, std::ios::binary);
    out.write(reinterpret_cast<const char*>(file.data()),
              static_cast<std::streamsize>(file.size()));
    if (ok != 0 && out) {
        VIPER_LOG_INFO("render", "screenshot {} ({}x{})", path_.string(), w, h);
    } else {
        VIPER_LOG_ERROR("render", "cannot write screenshot {}", path_.string());
    }
}

}  // namespace viper::render
