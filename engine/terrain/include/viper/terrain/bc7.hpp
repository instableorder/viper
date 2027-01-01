// BC7 blocks to pixels on the CPU, for who cannot leave that to the GPU (the map). It
// knows the two kinds of block that the bake's encoder writes for opaque
// pictures, modes 1 and 6.
#pragma once

#include <array>
#include <cstdint>
#include <span>
#include <vector>

namespace viper::terrain {

// 4 x 4 pixels, red, green and blue, row by row. False (out untouched) for another mode.
[[nodiscard]] bool decode_bc7_block(std::span<const std::uint8_t, 16> block,
                                    std::array<std::uint8_t, 48>& out);

// The largest mip of a tile's blocks (decode_bc7_tile()) as kBc7TileSize squared pixels, red,
// green and blue. False if a block is of another mode.
[[nodiscard]] bool bc7_pixels(std::span<const std::uint8_t> blocks, std::vector<std::uint8_t>& rgb);

}  // namespace viper::terrain
