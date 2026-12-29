// Screenshots: copy an output image (before the debug UI goes on top) into
// a host buffer, and write it as PNG once that frame's fence has signalled.
// A thread writes it: encoding takes several frames' time.
#pragma once

#include <viper/render/gpu.hpp>
#include <viper/render/graph.hpp>

#include <atomic>
#include <cstdint>
#include <filesystem>
#include <string>
#include <string_view>
#include <thread>

namespace viper::render {

class Screenshot {
public:
    explicit Screenshot(Gpu& gpu) : gpu_(gpu) {}
    Screenshot(const Screenshot&) = delete;
    Screenshot& operator=(const Screenshot&) = delete;
    Screenshot(Screenshot&&) = delete;
    Screenshot& operator=(Screenshot&&) = delete;
    ~Screenshot();  // waits for a file being written

    // `about`: text for the file (asset::png_text, "viper"), none if empty.
    void request(const std::filesystem::path& png, std::string_view about = {}) {
        request_ = png;
        request_about_ = about;
    }
    // Until the picture is copied: it shows a frame that is still to come.
    [[nodiscard]] bool due() const noexcept { return !request_.empty(); }
    // Until the file is complete.
    [[nodiscard]] bool pending() const noexcept { return due() || busy(); }

    // If a shot was requested, add the copy pass for this frame slot.
    // `copyable`: the image was created with TRANSFER_SRC usage.
    void add_pass(RenderGraph& graph, Image& image, VkExtent2D extent, bool copyable,
                  std::uint32_t slot);
    // Call after waiting on the slot's fence: starts writing the PNG if this
    // slot holds a shot.
    void finish(std::uint32_t slot);

private:
    // The buffer holds a shot that is not written yet.
    [[nodiscard]] bool busy() const noexcept { return slot_ != UINT32_MAX || writing_; }
    void write() const;

    Gpu& gpu_;
    std::filesystem::path request_;
    std::string request_about_;
    std::filesystem::path path_;
    std::string about_;
    std::uint32_t slot_ = UINT32_MAX;
    Buffer buffer_;
    VkExtent2D extent_{};
    VkFormat format_ = VK_FORMAT_UNDEFINED;
    std::thread writer_;
    std::atomic<bool> writing_ = false;  // the writer has all but request_ and slot_
};

}  // namespace viper::render
