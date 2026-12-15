// Screenshots: copy an output image (before the debug UI goes on top) into
// a host buffer, and write it as PNG once that frame's fence has signalled.
#pragma once

#include <viper/render/gpu.hpp>
#include <viper/render/graph.hpp>

#include <cstdint>
#include <filesystem>

namespace viper::render {

class Screenshot {
public:
    explicit Screenshot(Gpu& gpu) : gpu_(gpu) {}
    Screenshot(const Screenshot&) = delete;
    Screenshot& operator=(const Screenshot&) = delete;
    Screenshot(Screenshot&&) = delete;
    Screenshot& operator=(Screenshot&&) = delete;
    ~Screenshot() { gpu_.destroy(buffer_); }

    void request(const std::filesystem::path& png) { request_ = png; }
    [[nodiscard]] bool pending() const noexcept { return !request_.empty() || slot_ != UINT32_MAX; }

    // If a shot was requested, add the copy pass for this frame slot.
    // `copyable`: the image was created with TRANSFER_SRC usage.
    void add_pass(RenderGraph& graph, Image& image, VkExtent2D extent, bool copyable,
                  std::uint32_t slot);
    // Call after waiting on the slot's fence: writes the PNG if this slot
    // holds a shot.
    void finish(std::uint32_t slot);

private:
    Gpu& gpu_;
    std::filesystem::path request_;
    std::filesystem::path path_;
    std::uint32_t slot_ = UINT32_MAX;
    Buffer buffer_;
    VkExtent2D extent_{};
    VkFormat format_ = VK_FORMAT_UNDEFINED;
};

}  // namespace viper::render
