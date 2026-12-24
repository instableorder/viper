// Baked height tiles and the geographic quadtree they live on (DR-12).
//
// A tile at level z spans 180 / 2^z degrees of latitude and longitude;
// column x counts east from 180 W, row y counts south from 90 N. A height
// tile holds 257 x 257 posts (256 cells per side) whose edge posts repeat the
// neighbour's, heights in 1/16 m above the WGS-84 ellipsoid, one surface
// material per cell, and max heights per 16 x 16-cell block for ray
// marching. The byte layout is documented in tools/terrain/viper_terrain/tilefile.py.
#pragma once

#include <viper/terrain/material.hpp>

#include <array>
#include <compare>
#include <cstdint>
#include <span>
#include <string>
#include <vector>

namespace viper::terrain {

inline constexpr int kCells = 256;
inline constexpr int kPosts = kCells + 1;
inline constexpr int kBlock = 16;                // cells per max-height block side
inline constexpr int kBlocks = kCells / kBlock;  // blocks per tile side
inline constexpr double kQuantum = 1.0 / 16.0;   // metres per height step

[[nodiscard]] constexpr double span_deg(int z) noexcept {
    double s = 180.0;
    for (int i = 0; i < z; ++i) {
        s *= 0.5;
    }
    return s;
}

struct TileKey {
    std::uint32_t z = 0;
    std::uint32_t x = 0;
    std::uint32_t y = 0;
    friend constexpr auto operator<=>(const TileKey&, const TileKey&) = default;
};

// Inclusive range of tiles at one level.
struct TileRect {
    std::uint32_t z = 0;
    std::uint32_t x0 = 0, y0 = 0, x1 = 0, y1 = 0;
    [[nodiscard]] constexpr bool contains(const TileKey& k) const noexcept {
        return k.z == z && k.x >= x0 && k.x <= x1 && k.y >= y0 && k.y <= y1;
    }
};

[[nodiscard]] constexpr std::size_t idx(int row, int width, int col) noexcept {
    return static_cast<std::size_t>(row) * static_cast<std::size_t>(width) +
           static_cast<std::size_t>(col);
}

struct HeightTile {
    TileKey key;
    std::int32_t base = 0;             // 1/16 m
    std::int32_t min = 0;              // 1/16 m
    std::int32_t tile_max = 0;         // 1/16 m, over this tile and its 8 neighbours
    std::vector<std::uint16_t> posts;  // kPosts * kPosts, relative to base
    std::array<std::int32_t, static_cast<std::size_t>(kBlocks) * kBlocks>
        block_max{};                     // 1/16 m, dilated
    std::vector<std::uint8_t> material;  // kCells * kCells, or empty
    std::vector<std::uint16_t> sources;  // rows of the theatre source table
    // Built at load, not stored: max post height (1/16 m) per group of
    // 2^m x 2^m cells for m = 1, 2, 3 (mip[m - 1], (256 >> m)^2 entries,
    // row-major), not dilated and from this tile's posts only.
    std::array<std::vector<std::int32_t>, 3> mip;

    [[nodiscard]] double height(int row, int col) const noexcept {
        return static_cast<double>(base + posts[idx(row, kPosts, col)]) * kQuantum;
    }
    [[nodiscard]] Material material_at(int row, int col) const noexcept {
        if (material.empty()) {
            return Material::Unknown;
        }
        return static_cast<Material>(material[idx(row, kCells, col)]);
    }
    [[nodiscard]] double mip_max_m(int m, int row, int col) const noexcept {
        return static_cast<double>(
                   mip[static_cast<std::size_t>(m - 1)][idx(row, kCells >> m, col)]) *
               kQuantum;
    }
    [[nodiscard]] double block_max_m(int block_row, int block_col) const noexcept {
        return static_cast<double>(block_max[idx(block_row, kBlocks, block_col)]) * kQuantum;
    }
};

// Decode a .vht file. Returns false and sets error on any malformed input
// (wrong magic or version, truncated data, bad zlib stream, hash mismatch).
[[nodiscard]] bool decode_tile(std::span<const std::uint8_t> bytes, HeightTile& out,
                               std::string& error);

// BC7 imagery tile (.vbc, tools/terrain/viper_terrain/bc7.py): 256 x 256
// texels, 9 mips, each mip's 4 x 4 blocks of 16 bytes row by row, largest
// first, mips under 4 x 4 one block.
inline constexpr std::uint32_t kBc7TileSize = 256;
inline constexpr std::uint32_t kBc7TileMips = 9;
// Bytes of BC7 data in one tile (all mips).
[[nodiscard]] constexpr std::size_t bc7_tile_bytes() noexcept {
    std::size_t n = 0;
    for (std::uint32_t m = 0, s = kBc7TileSize; m < kBc7TileMips; ++m, s = s > 1 ? s / 2 : 1) {
        const std::size_t b = s < 4 ? 1 : s / 4;
        n += b * b * 16;
    }
    return n;
}
// Inflate a .vbc tile into its BC7 blocks (bc7_tile_bytes() of them).
// Returns false and sets error on a wrong header or a bad stream.
[[nodiscard]] bool decode_bc7_tile(std::span<const std::uint8_t> bytes,
                                   std::vector<std::uint8_t>& blocks, std::string& error);

// Copy one image into its quarter of an image twice as wide and high: column
// dx and row dy (0 or 1, rows from the top). A row is a row of pixels, or of
// 4 x 4 blocks for BC7; `row_bytes` is the small image's.
void place_quarter(std::span<const std::uint8_t> image, std::size_t row_bytes, std::uint32_t dx,
                   std::uint32_t dy, std::span<std::uint8_t> out);

// An RGB image of 2 size x 2 size pixels at half size, each pixel the mean of four.
void halve_rgb(std::span<const std::uint8_t> image, std::size_t size,
               std::vector<std::uint8_t>& out);

}  // namespace viper::terrain
