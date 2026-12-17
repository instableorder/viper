// Backdrop grid (terrain plan PR 5): the .vbd reader and its interpolation,
// on a small file written here (zlib stored block, no compressor needed).
#include "test_harness.hpp"

#include <viper/terrain/backdrop.hpp>

#include <cmath>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

using namespace viper;

namespace {

void put(std::vector<std::uint8_t>& b, const void* p, std::size_t n) {
    const std::size_t at = b.size();
    b.resize(at + n);
    std::memcpy(b.data() + at, p, n);
}

// A VBD1 file: 3 columns x 2 rows from (37 N, 116 W), 0.5 deg apart.
std::filesystem::path write_grid(const char* magic) {
    const std::int16_t h[6] = {100, 200, 300, 400, 500, 600};
    std::vector<std::uint8_t> raw(sizeof h);
    std::memcpy(raw.data(), h, sizeof h);
    std::vector<std::uint8_t> b;
    put(b, magic, 4);
    const std::uint32_t cols = 3, rows = 2, n = sizeof h;
    const double north = 37.0, west = -116.0, step = 0.5;
    put(b, &cols, 4);
    put(b, &rows, 4);
    put(b, &north, 8);
    put(b, &west, 8);
    put(b, &step, 8);
    put(b, &n, 4);
    // zlib: header, one final stored block, Adler-32 (big-endian).
    b.insert(b.end(), {0x78, 0x01, 0x01});
    const auto len = static_cast<std::uint16_t>(raw.size());
    const auto nlen = static_cast<std::uint16_t>(~len);
    put(b, &len, 2);
    put(b, &nlen, 2);
    b.insert(b.end(), raw.begin(), raw.end());
    std::uint32_t s1 = 1, s2 = 0;
    for (const std::uint8_t c : raw) {
        s1 = (s1 + c) % 65521;
        s2 = (s2 + s1) % 65521;
    }
    const std::uint32_t adler = (s2 << 16) | s1;
    b.insert(b.end(),
             {static_cast<std::uint8_t>(adler >> 24), static_cast<std::uint8_t>(adler >> 16),
              static_cast<std::uint8_t>(adler >> 8), static_cast<std::uint8_t>(adler)});
    const auto p = std::filesystem::temp_directory_path() / "viper-test-backdrop.vbd";
    std::ofstream f(p, std::ios::binary);
    f.write(reinterpret_cast<const char*>(b.data()), static_cast<std::streamsize>(b.size()));
    return p;
}

}  // namespace

VIPER_TEST("backdrop grid reads and interpolates") {
    terrain::BackdropGrid g;
    std::string err;
    const auto p = write_grid("VBD1");
    CHECK(terrain::read_backdrop(p, g, err));
    CHECK(g.cols == 3 && g.rows == 2);
    CHECK(g.south() == 36.5 && g.east() == -115.0);
    CHECK(g.height(37.0, -116.0).value_or(0) == 100.0);
    CHECK(g.height(36.5, -115.0).value_or(0) == 600.0);
    // Middle of the west cell: mean of 100, 200, 400, 500.
    CHECK(std::abs(g.height(36.75, -115.75).value_or(0) - 300.0) < 1e-9);
    CHECK(!g.height(38.0, -116.0).has_value());
    CHECK(std::abs(g.height_clamped(40.0, -120.0) - 100.0) < 1e-9);
    CHECK(std::abs(g.mean() - 350.0) < 1e-9);
    std::filesystem::remove(p);
}

VIPER_TEST("backdrop reader rejects other files") {
    terrain::BackdropGrid g;
    std::string err;
    const auto p = write_grid("VBDX");
    CHECK(!terrain::read_backdrop(p, g, err));
    CHECK(g.empty() && !err.empty());
    std::filesystem::remove(p);
}
