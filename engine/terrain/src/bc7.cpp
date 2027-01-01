#include <viper/terrain/bc7.hpp>
#include <viper/terrain/tile.hpp>

#include <algorithm>
#include <bit>
#include <cstddef>
#include <cstring>

namespace viper::terrain {

namespace {

static_assert(std::endian::native == std::endian::little);

// Mode 1 divides a block's pixels between two pairs of colours, in one of 64 ways. A bit for each
// pixel of the second pair, and the pixel of it whose index is stored one bit shorter.
constexpr std::array<std::uint16_t, 64> kSecondHalf{
    0xCCCC, 0x8888, 0xEEEE, 0xECC8, 0xC880, 0xFEEC, 0xFEC8, 0xEC80, 0xC800, 0xFFEC, 0xFE80,
    0xE800, 0xFFE8, 0xFF00, 0xFFF0, 0xF000, 0xF710, 0x008E, 0x7100, 0x08CE, 0x008C, 0x7310,
    0x3100, 0x8CCE, 0x088C, 0x3110, 0x6666, 0x366C, 0x17E8, 0x0FF0, 0x718E, 0x399C, 0xAAAA,
    0xF0F0, 0x5A5A, 0x33CC, 0x3C3C, 0x55AA, 0x9696, 0xA55A, 0x73CE, 0x13C8, 0x324C, 0x3BDC,
    0x6996, 0xC33C, 0x9966, 0x0660, 0x0272, 0x04E4, 0x4E40, 0x2720, 0xC936, 0x936C, 0x39C6,
    0x639C, 0x9336, 0x9CC6, 0x817E, 0xE718, 0xCCF0, 0x0FCC, 0x7744, 0xEE22};
constexpr std::array<std::uint8_t, 64> kSecondAnchor{
    15, 15, 15, 15, 15, 15, 15, 15, 15, 15, 15, 15, 15, 15, 15, 15, 15, 2,  8, 2, 2, 8,
    8,  15, 2,  8,  2,  2,  8,  8,  2,  2,  15, 15, 6,  8,  2,  8,  15, 15, 2, 8, 2, 2,
    2,  15, 15, 6,  6,  2,  6,  8,  15, 15, 2,  2,  15, 15, 15, 15, 15, 2,  2, 15};

// How far a pixel is from the first colour to the second, in 64ths.
constexpr std::array<std::uint32_t, 8> kSteps8{0, 9, 18, 27, 37, 46, 55, 64};
constexpr std::array<std::uint32_t, 16> kSteps16{0,  4,  9,  13, 17, 21, 26, 30,
                                                 34, 38, 43, 47, 51, 55, 60, 64};

class Bits {
public:
    explicit Bits(std::span<const std::uint8_t, 16> block) {
        std::memcpy(&low_, block.data(), sizeof low_);
        std::memcpy(&high_, block.data() + sizeof low_, sizeof high_);
    }
    // The next n bits, at least 1 and at most 32.
    std::uint32_t take(unsigned n) {
        const std::uint64_t taken = low_ & ((std::uint64_t{1} << n) - 1);
        low_ = (low_ >> n) | (high_ << (64 - n));
        high_ >>= n;
        return static_cast<std::uint32_t>(taken);
    }

private:
    std::uint64_t low_ = 0;
    std::uint64_t high_ = 0;
};

using Colour = std::array<std::uint32_t, 3>;

void put(std::array<std::uint8_t, 48>& out, std::size_t pixel, const Colour& a, const Colour& b,
         std::uint32_t step) {
    for (std::size_t c = 0; c < a.size(); ++c) {
        out[pixel * 3 + c] =
            static_cast<std::uint8_t>((a[c] * (64 - step) + b[c] * step + 32) >> 6);
    }
}

void decode_mode_1(Bits bits, std::array<std::uint8_t, 48>& out) {
    const std::uint32_t division = bits.take(6);
    std::array<Colour, 4> ends{};  // two pairs
    for (std::size_t c = 0; c < 3; ++c) {
        for (Colour& end : ends) {
            end[c] = bits.take(6);
        }
    }
    for (std::size_t pair = 0; pair < 2; ++pair) {
        const std::uint32_t lowest_bit = bits.take(1);
        for (Colour* end : {&ends[pair * 2], &ends[pair * 2 + 1]}) {
            for (std::uint32_t& v : *end) {
                v = v << 1 | lowest_bit;  // 7 bits, then stretched to 8
                v = v << 1 | v >> 6;
            }
        }
    }
    for (std::size_t pixel = 0; pixel < 16; ++pixel) {
        const std::size_t pair = kSecondHalf[division] >> pixel & 1U;
        const bool anchor = pixel == 0 || pixel == kSecondAnchor[division];
        put(out, pixel, ends[pair * 2], ends[pair * 2 + 1], kSteps8[bits.take(anchor ? 2 : 3)]);
    }
}

void decode_mode_6(Bits bits, std::array<std::uint8_t, 48>& out) {
    std::array<Colour, 2> ends{};
    for (std::size_t c = 0; c < 3; ++c) {
        for (Colour& end : ends) {
            end[c] = bits.take(7);
        }
    }
    (void)bits.take(14);  // opacity
    for (Colour& end : ends) {
        const std::uint32_t lowest_bit = bits.take(1);
        for (std::uint32_t& v : end) {
            v = v << 1 | lowest_bit;
        }
    }
    for (std::size_t pixel = 0; pixel < 16; ++pixel) {
        put(out, pixel, ends[0], ends[1], kSteps16[bits.take(pixel == 0 ? 3 : 4)]);
    }
}

}  // namespace

bool decode_bc7_block(std::span<const std::uint8_t, 16> block, std::array<std::uint8_t, 48>& out) {
    Bits bits{block};
    // The mode is the number of zeros before the first one.
    switch (std::countr_zero(block[0])) {
        case 1:
            (void)bits.take(2);
            decode_mode_1(bits, out);
            return true;
        case 6:
            (void)bits.take(7);
            decode_mode_6(bits, out);
            return true;
        default: return false;
    }
}

bool bc7_pixels(std::span<const std::uint8_t> blocks, std::vector<std::uint8_t>& rgb) {
    constexpr std::size_t kSide = kBc7TileSize / 4;
    constexpr std::size_t kRow = std::size_t{kBc7TileSize} * 3;
    if (blocks.size() < kSide * kSide * 16) {
        return false;
    }
    rgb.resize(kRow * kBc7TileSize);
    std::array<std::uint8_t, 48> pixels{};
    for (std::size_t i = 0; i < kSide * kSide; ++i) {
        if (!decode_bc7_block(blocks.subspan(i * 16).first<16>(), pixels)) {
            return false;
        }
        std::uint8_t* const corner = &rgb[i / kSide * 4 * kRow + i % kSide * 12];
        for (std::size_t row = 0; row < 4; ++row) {
            std::copy_n(&pixels[row * 12], 12, corner + row * kRow);
        }
    }
    return true;
}

}  // namespace viper::terrain
