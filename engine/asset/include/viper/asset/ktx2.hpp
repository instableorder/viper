// KTX2 texture containers (Khronos KTX 2.0), the format the modelling guide
// asks for and the one glTF names through KHR_texture_basisu.
//
// Viper reads only what it can upload as is: one 2D image (no array layers,
// cube faces or depth), any Vulkan format, no supercompression. Block
// compression (BC7 colour, BC5 normals) is done when the texture is baked;
// Basis Universal and zstd supercompression would need a transcoder at load
// and are refused with a message that says so.
#pragma once

#include <cstdint>
#include <span>
#include <string>
#include <vector>

namespace viper::asset {

struct Ktx2Level {
    std::uint64_t offset = 0;  // into the file's bytes
    std::uint64_t size = 0;
};

struct Ktx2Info {
    std::uint32_t vk_format = 0;  // a VkFormat value
    std::uint32_t width = 0;
    std::uint32_t height = 0;
    std::vector<Ktx2Level> levels;  // level 0 is the full size
};

// False with a message if the bytes are not a KTX2 file Viper can upload.
[[nodiscard]] bool parse_ktx2(std::span<const std::uint8_t> bytes, Ktx2Info& out,
                              std::string& error);

}  // namespace viper::asset
