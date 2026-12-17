#include <viper/terrain/backdrop.hpp>

#include <algorithm>
#include <cmath>
#include <cstring>
#include <fstream>
#include <iterator>
#include <zlib.h>

namespace viper::terrain {

double BackdropGrid::height_clamped(double lat_deg, double lon_deg) const noexcept {
    if (empty()) {
        return 0.0;
    }
    const double r = std::clamp((north - lat_deg) / step, 0.0, rows - 1.0);
    const double c = std::clamp((lon_deg - west) / step, 0.0, cols - 1.0);
    // The cell's north-west post; on the last row or column, the cell before.
    const auto i = std::min(static_cast<std::size_t>(r), std::size_t{rows} - 2);
    const auto j = std::min(static_cast<std::size_t>(c), std::size_t{cols} - 2);
    const double fr = r - static_cast<double>(i);
    const double fc = c - static_cast<double>(j);
    const auto at = [&](std::size_t y, std::size_t x) {
        return static_cast<double>(heights[(y * cols) + x]);
    };
    const double top = at(i, j) + (fc * (at(i, j + 1) - at(i, j)));
    const double bot = at(i + 1, j) + (fc * (at(i + 1, j + 1) - at(i + 1, j)));
    return top + (fr * (bot - top));
}

std::optional<double> BackdropGrid::height(double lat_deg, double lon_deg) const noexcept {
    if (empty() || lat_deg > north || lat_deg < south() || lon_deg < west || lon_deg > east()) {
        return std::nullopt;
    }
    return height_clamped(lat_deg, lon_deg);
}

double BackdropGrid::mean() const noexcept {
    if (empty()) {
        return 0.0;
    }
    double sum = 0.0;
    for (const std::int16_t h : heights) {
        sum += h;
    }
    return sum / static_cast<double>(heights.size());
}

bool read_backdrop(const std::filesystem::path& path, BackdropGrid& out, std::string& error) {
    out = {};
    std::ifstream f(path, std::ios::binary);
    if (!f) {
        error = "cannot open " + path.string();
        return false;
    }
    const std::vector<std::uint8_t> b((std::istreambuf_iterator<char>(f)),
                                      std::istreambuf_iterator<char>());
    constexpr std::size_t kHeader = 40;
    if (b.size() < kHeader || std::memcmp(b.data(), "VBD1", 4) != 0) {
        error = path.string() + ": not a backdrop file (VBD1)";
        return false;
    }
    const auto u32 = [&](std::size_t at) {
        std::uint32_t v = 0;
        std::memcpy(&v, &b[at], 4);
        return v;
    };
    const auto f64 = [&](std::size_t at) {
        double v = 0.0;
        std::memcpy(&v, &b[at], 8);
        return v;
    };
    out.cols = u32(4);
    out.rows = u32(8);
    out.north = f64(12);
    out.west = f64(20);
    out.step = f64(28);
    const std::uint32_t n = u32(36);
    if (out.cols < 2 || out.rows < 2 || out.cols > 20000 || out.rows > 20000 || !(out.step > 0.0) ||
        n != std::size_t{out.cols} * out.rows * 2) {
        error = path.string() + ": bad backdrop header";
        out = {};
        return false;
    }
    out.heights.resize(std::size_t{out.cols} * out.rows);
    uLongf len = n;
    if (uncompress(reinterpret_cast<Bytef*>(out.heights.data()), &len, &b[kHeader],
                   static_cast<uLong>(b.size() - kHeader)) != Z_OK ||
        len != n) {
        error = path.string() + ": backdrop data does not inflate";
        out = {};
        return false;
    }
    return true;
}

}  // namespace viper::terrain
