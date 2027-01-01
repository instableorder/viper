// BC7 blocks to pixels. What to expect comes from bcdec (github.com/iOrange/bcdec), for blocks
// that the bake wrote.
#include "test_harness.hpp"

#include <viper/terrain/bc7.hpp>
#include <viper/terrain/tile.hpp>

#include <algorithm>
#include <array>
#include <cstdint>
#include <vector>

namespace terrain = viper::terrain;

namespace {

using Block = std::array<std::uint8_t, 16>;
using Pixels = std::array<std::uint8_t, 48>;

constexpr Block kMode1{54, 51, 60, 195, 242, 59, 195, 42, 202, 162, 204, 161, 175, 254, 202, 20};
constexpr Pixels kMode1Pixels{200, 196, 166, 198, 194, 164, 200, 196, 166, 205, 201, 169,
                              196, 192, 163, 193, 189, 161, 196, 192, 163, 202, 198, 167,
                              193, 193, 161, 193, 193, 161, 196, 196, 166, 202, 202, 173,
                              195, 195, 163, 198, 198, 168, 202, 202, 173, 205, 205, 177};
// Made up, so that every bit counts.
constexpr Block kMode6{64, 18, 52, 86, 120, 154, 60, 222, 161, 35, 69, 103, 137, 171, 205, 239};
constexpr Pixels kMode6Pixels{73,  99, 159, 132, 40, 104, 91,  81, 142, 85,  87, 147,
                              102, 70, 132, 96,  76, 137, 114, 58, 121, 109, 63, 126,
                              125, 47, 110, 120, 52, 115, 138, 34, 99,  132, 40, 104,
                              149, 23, 89,  143, 29, 94,  161, 11, 77,  156, 17, 82};

}  // namespace

VIPER_TEST("bc7: a block of each mode that the bake writes") {
    Pixels pixels{};
    CHECK(terrain::decode_bc7_block(kMode1, pixels));
    CHECK(pixels == kMode1Pixels);
    CHECK(terrain::decode_bc7_block(kMode6, pixels));
    CHECK(pixels == kMode6Pixels);
    // Another mode is refused, and so is a block of none.
    CHECK(!terrain::decode_bc7_block(Block{1}, pixels));
    CHECK(!terrain::decode_bc7_block(Block{0}, pixels));
    CHECK(pixels == kMode6Pixels);
}

VIPER_TEST("bc7: a tile's blocks lie row by row") {
    std::vector<std::uint8_t> blocks;
    for (int i = 0; i < 64 * 64; ++i) {
        const Block& block = i == 65 ? kMode1 : kMode6;
        blocks.insert(blocks.end(), block.begin(), block.end());
    }
    std::vector<std::uint8_t> rgb;
    CHECK(terrain::bc7_pixels(blocks, rgb));
    CHECK(rgb.size() == std::size_t{256} * 256 * 3);
    for (std::size_t row = 0; row < 4; ++row) {
        // The second block of the second row of blocks.
        const auto at = static_cast<std::ptrdiff_t>(((4 + row) * 256 + 4) * 3);
        CHECK(std::equal(rgb.begin() + at, rgb.begin() + at + 12,
                         kMode1Pixels.begin() + static_cast<std::ptrdiff_t>(row * 12)));
    }
    blocks[160] = 1;
    CHECK(!terrain::bc7_pixels(blocks, rgb));
    blocks.resize(100);
    CHECK(!terrain::bc7_pixels(blocks, rgb));
}
