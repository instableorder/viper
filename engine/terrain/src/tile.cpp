#include <viper/core/binary_io.hpp>
#include <viper/core/hash.hpp>
#include <viper/terrain/tile.hpp>

#include <algorithm>
#include <cassert>
#include <cstring>
#include <zlib.h>

namespace viper::terrain {

namespace {

constexpr std::uint16_t kVersion = 1;

bool inflate_all(std::span<const std::uint8_t> in, std::vector<std::uint8_t>& out) {
    auto dest_len = static_cast<uLongf>(out.size());
    const int rc = uncompress(out.data(), &dest_len, in.data(), static_cast<uLong>(in.size()));
    return rc == Z_OK && dest_len == out.size();
}

// Max-height mips for ray marching: level 1 from the posts (each 2x2-cell
// group spans 3x3 posts), then each level from the one below.
void build_mips(HeightTile& t) {
    constexpr int kN1 = kCells / 2;
    auto& m1 = t.mip[0];
    m1.assign(static_cast<std::size_t>(kN1) * kN1, 0);
    for (int row = 0; row < kN1; ++row) {
        for (int col = 0; col < kN1; ++col) {
            std::int32_t top = 0;
            for (int dr = 0; dr <= 2; ++dr) {
                for (int dc = 0; dc <= 2; ++dc) {
                    top = std::max<std::int32_t>(top,
                                                 t.posts[idx(2 * row + dr, kPosts, 2 * col + dc)]);
                }
            }
            m1[idx(row, kN1, col)] = t.base + top;
        }
    }
    for (std::size_t level = 2; level <= 3; ++level) {
        const int n = kCells >> level;
        const auto& below = t.mip[level - 2];
        auto& cur = t.mip[level - 1];
        cur.assign(static_cast<std::size_t>(n) * static_cast<std::size_t>(n), 0);
        for (int row = 0; row < n; ++row) {
            for (int col = 0; col < n; ++col) {
                const std::int32_t a = std::max(below[idx(2 * row, 2 * n, 2 * col)],
                                                below[idx(2 * row, 2 * n, 2 * col + 1)]);
                const std::int32_t b = std::max(below[idx(2 * row + 1, 2 * n, 2 * col)],
                                                below[idx(2 * row + 1, 2 * n, 2 * col + 1)]);
                cur[idx(row, n, col)] = std::max(a, b);
            }
        }
    }
}

}  // namespace

bool decode_tile(std::span<const std::uint8_t> bytes, HeightTile& out, std::string& error) {
    core::ByteReader r(bytes);
    const auto magic = r.get_bytes(4);
    if (magic.size() != 4 || magic[0] != 'V' || magic[1] != 'H' || magic[2] != 'T' ||
        magic[3] != '1') {
        error = "not a VHT1 height tile";
        return false;
    }
    const auto version = r.get<std::uint16_t>();
    const auto z = r.get<std::uint8_t>();
    const auto flags = r.get<std::uint8_t>();
    const auto x = r.get<std::uint32_t>();
    const auto y = r.get<std::uint32_t>();
    const auto posts = r.get<std::uint16_t>();
    const auto block = r.get<std::uint16_t>();
    out.base = r.get<std::int32_t>();
    out.min = r.get<std::int32_t>();
    out.tile_max = r.get<std::int32_t>();
    const auto n_sources = r.get<std::uint16_t>();
    out.sources.resize(n_sources);
    for (auto& s : out.sources) {
        s = r.get<std::uint16_t>();
    }
    const auto size = r.get<std::uint32_t>();
    const auto csize = r.get<std::uint32_t>();
    const auto hash = r.get<std::uint64_t>();
    const auto packed = r.get_bytes(csize);
    if (!r.ok() || version != kVersion || posts != kPosts || block != kBlock) {
        error = "unsupported or truncated tile header";
        return false;
    }
    const bool has_material = (flags & 1U) != 0;
    constexpr std::size_t kPostCount = static_cast<std::size_t>(kPosts) * kPosts;
    constexpr std::size_t kCellCount = static_cast<std::size_t>(kCells) * kCells;
    const std::size_t expect = 2 * kPostCount + 4 * static_cast<std::size_t>(kBlocks) * kBlocks +
                               (has_material ? kCellCount : 0);
    if (size != expect) {
        error = "tile payload size mismatch";
        return false;
    }
    std::vector<std::uint8_t> payload(size);
    if (!inflate_all(packed, payload)) {
        error = "tile payload does not inflate";
        return false;
    }
    core::StateHasher h;
    for (std::uint8_t b : payload) {
        h.add_byte(b);
    }
    if (h.value() != hash) {
        error = "tile payload hash mismatch";
        return false;
    }

    out.key = {z, x, y};
    // Undo the a + b - c predictor (all arithmetic mod 2^16).
    out.posts.resize(kPostCount);
    const std::uint8_t* lo = payload.data();
    const std::uint8_t* hi = payload.data() + kPostCount;
    for (int i = 0; i < kPosts; ++i) {
        for (int j = 0; j < kPosts; ++j) {
            const std::size_t k = idx(i, kPosts, j);
            const auto d = static_cast<std::uint32_t>(lo[k] | (hi[k] << 8U));
            std::uint32_t p = 0;
            if (i == 0 && j > 0) {
                p = out.posts[k - 1];
            } else if (j == 0 && i > 0) {
                p = out.posts[k - kPosts];
            } else if (i > 0) {
                p = static_cast<std::uint32_t>(out.posts[k - 1]) + out.posts[k - kPosts] -
                    out.posts[k - kPosts - 1];
            }
            out.posts[k] = static_cast<std::uint16_t>((p + d) & 0xffffU);
        }
    }
    core::ByteReader rest(std::span{payload}.subspan(2 * kPostCount));
    for (auto& m : out.block_max) {
        m = rest.get<std::int32_t>();
    }
    if (has_material) {
        const auto mat = rest.get_bytes(kCellCount);
        out.material.assign(mat.begin(), mat.end());
    } else {
        out.material.clear();
    }
    if (!rest.ok()) {
        error = "tile payload truncated";
        return false;
    }
    build_mips(out);
    return true;
}

bool decode_bc7_tile(std::span<const std::uint8_t> bytes, std::vector<std::uint8_t>& blocks,
                     std::string& error) {
    core::ByteReader r(bytes);
    const auto magic = r.get_bytes(4);
    const auto size = r.get<std::uint32_t>();
    const auto mips = r.get<std::uint32_t>();
    const auto n = r.get<std::uint32_t>();
    if (!r.ok() || magic.size() != 4 || magic[0] != 'V' || magic[1] != 'B' || magic[2] != 'C' ||
        magic[3] != '7') {
        error = "not a BC7 imagery tile";
        return false;
    }
    if (size != kBc7TileSize || mips != kBc7TileMips || n != bc7_tile_bytes()) {
        error = "BC7 imagery tile of an unsupported size";
        return false;
    }
    blocks.resize(n);
    if (!inflate_all(bytes.subspan(16), blocks)) {
        error = "BC7 imagery tile does not inflate";
        return false;
    }
    return true;
}

void place_quarter(std::span<const std::uint8_t> image, std::size_t row_bytes, std::uint32_t dx,
                   std::uint32_t dy, std::span<std::uint8_t> out) {
    const std::size_t rows = image.size() / row_bytes;
    assert(out.size() == 4 * image.size() && dx < 2 && dy < 2);
    for (std::size_t y = 0; y < rows; ++y) {
        const std::size_t at = ((dy * rows + y) * 2 + dx) * row_bytes;
        std::memcpy(out.data() + at, image.data() + y * row_bytes, row_bytes);
    }
}

void halve_rgb(std::span<const std::uint8_t> image, std::size_t size,
               std::vector<std::uint8_t>& out) {
    assert(image.size() == 4 * size * size * 3);
    out.resize(size * size * 3);
    const std::size_t row = 2 * size * 3;
    for (std::size_t y = 0; y < size; ++y) {
        for (std::size_t x = 0; x < size * 3; ++x) {
            const std::size_t at = 2 * y * row + (x / 3) * 6 + x % 3;
            const unsigned sum =
                0U + image[at] + image[at + 3] + image[at + row] + image[at + row + 3];
            out[(y * size * 3) + x] = static_cast<std::uint8_t>((sum + 2) / 4);
        }
    }
}

}  // namespace viper::terrain
