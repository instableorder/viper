#include <viper/asset/png_text.hpp>

#include <algorithm>
#include <array>

namespace viper::asset {

namespace {

constexpr std::array<std::uint8_t, 8> kSignature{0x89, 'P', 'N', 'G', '\r', '\n', 0x1A, '\n'};
constexpr std::string_view kText = "tEXt";

// PNG's checksum of a chunk's type and data (CRC-32, ISO 3309).
std::uint32_t crc(std::span<const std::uint8_t> bytes) {
    std::uint32_t c = 0xFFFFFFFFU;
    for (const std::uint8_t b : bytes) {
        c ^= b;
        for (int bit = 0; bit < 8; ++bit) {
            c = (c & 1U) != 0U ? 0xEDB88320U ^ (c >> 1U) : c >> 1U;
        }
    }
    return ~c;
}

void put_u32(std::vector<std::uint8_t>& out, std::uint32_t v) {
    for (const int shift : {24, 16, 8, 0}) {
        out.push_back(static_cast<std::uint8_t>(v >> static_cast<unsigned>(shift)));
    }
}

std::uint32_t get_u32(std::span<const std::uint8_t> at) {
    return (std::uint32_t{at[0]} << 24U) | (std::uint32_t{at[1]} << 16U) |
           (std::uint32_t{at[2]} << 8U) | at[3];
}

}  // namespace

std::vector<std::uint8_t> png_text_chunk(std::string_view keyword, std::string_view text) {
    std::vector<std::uint8_t> chunk;
    put_u32(chunk, static_cast<std::uint32_t>(keyword.size() + 1 + text.size()));
    chunk.insert(chunk.end(), kText.begin(), kText.end());
    chunk.insert(chunk.end(), keyword.begin(), keyword.end());
    chunk.push_back(0);
    chunk.insert(chunk.end(), text.begin(), text.end());
    put_u32(chunk, crc(std::span{chunk}.subspan(4)));
    return chunk;
}

std::optional<std::string> png_text(std::span<const std::uint8_t> file, std::string_view keyword) {
    if (file.size() < kSignature.size() ||
        !std::equal(kSignature.begin(), kSignature.end(), file.begin())) {
        return std::nullopt;
    }
    constexpr std::size_t kAround = 12;  // length, type and checksum
    std::span<const std::uint8_t> rest = file.subspan(kSignature.size());
    while (rest.size() >= kAround) {
        const std::size_t length = get_u32(rest);
        if (length > rest.size() - kAround) {
            return std::nullopt;
        }
        const std::span<const std::uint8_t> data = rest.subspan(8, length);
        const bool is_text = std::equal(kText.begin(), kText.end(), rest.begin() + 4);
        if (is_text && length > keyword.size() && data[keyword.size()] == 0 &&
            std::equal(keyword.begin(), keyword.end(), data.begin())) {
            const std::span<const std::uint8_t> text = data.subspan(keyword.size() + 1);
            return std::string{text.begin(), text.end()};
        }
        rest = rest.subspan(length + kAround);
    }
    return std::nullopt;
}

}  // namespace viper::asset
