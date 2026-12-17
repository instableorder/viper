#include <viper/asset/ktx2.hpp>

#include <array>
#include <cstring>

namespace viper::asset {

namespace {

constexpr std::array<std::uint8_t, 12> kIdentifier = {0xAB, 'K',  'T',  'X',  ' ',  '2',
                                                      '0',  0xBB, '\r', '\n', 0x1A, '\n'};
constexpr std::size_t kHeaderSize = 80;  // identifier, 9 x u32, 4 x u32 + 2 x u64 index
constexpr std::size_t kLevelEntrySize = 24;

std::uint32_t u32_at(std::span<const std::uint8_t> b, std::size_t at) {
    std::uint32_t v = 0;
    for (int i = 3; i >= 0; --i) {
        v = (v << 8) | b[at + static_cast<std::size_t>(i)];
    }
    return v;
}

std::uint64_t u64_at(std::span<const std::uint8_t> b, std::size_t at) {
    return static_cast<std::uint64_t>(u32_at(b, at)) |
           (static_cast<std::uint64_t>(u32_at(b, at + 4)) << 32);
}

}  // namespace

bool parse_ktx2(std::span<const std::uint8_t> bytes, Ktx2Info& out, std::string& error) {
    if (bytes.size() < kHeaderSize ||
        std::memcmp(bytes.data(), kIdentifier.data(), kIdentifier.size()) != 0) {
        error = "not a KTX2 file";
        return false;
    }
    const std::uint32_t vk_format = u32_at(bytes, 12);
    const std::uint32_t width = u32_at(bytes, 20);
    const std::uint32_t height = u32_at(bytes, 24);
    const std::uint32_t depth = u32_at(bytes, 28);
    const std::uint32_t layers = u32_at(bytes, 32);
    const std::uint32_t faces = u32_at(bytes, 36);
    const std::uint32_t level_count = u32_at(bytes, 40);
    const std::uint32_t supercompression = u32_at(bytes, 44);

    if (vk_format == 0) {
        error = "KTX2 with VK_FORMAT_UNDEFINED (Basis Universal) needs a transcoder; bake BC7/BC5";
        return false;
    }
    if (supercompression != 0) {
        error = "KTX2 supercompression " + std::to_string(supercompression) +
                " is not supported; bake without zstd or Basis";
        return false;
    }
    if (width == 0 || height == 0 || depth > 1 || layers > 1 || faces != 1) {
        error = "KTX2 must be one 2D image (no depth, array layers or cube faces)";
        return false;
    }
    const std::uint32_t levels = level_count == 0 ? 1 : level_count;
    if (levels > 16 || bytes.size() < kHeaderSize + kLevelEntrySize * levels) {
        error = "KTX2 level index is damaged";
        return false;
    }

    out = {};
    out.vk_format = vk_format;
    out.width = width;
    out.height = height;
    for (std::uint32_t i = 0; i < levels; ++i) {
        const std::size_t at = kHeaderSize + kLevelEntrySize * i;
        const Ktx2Level level{u64_at(bytes, at), u64_at(bytes, at + 8)};
        if (level.size == 0 || level.offset > bytes.size() ||
            level.size > bytes.size() - level.offset) {
            error = "KTX2 level " + std::to_string(i) + " lies outside the file";
            return false;
        }
        out.levels.push_back(level);
    }
    return true;
}

}  // namespace viper::asset
