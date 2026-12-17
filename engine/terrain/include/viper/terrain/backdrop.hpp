// The ground beyond the theatre's box (terrain plan PR 5): one coarse grid
// of heights out to about 600 km, written by tools/terrain/backdrop.py
// (layout in viper_terrain/backdrop.py) as backdrop.vbd and named by the
// index's "backdrop" line. Scenery for the renderer's horizon only: the
// sim's ground outside the box stays the ellipsoid (DR-12).
#pragma once

#include <cstdint>
#include <filesystem>
#include <optional>
#include <string>
#include <vector>

namespace viper::terrain {

struct BackdropGrid {
    double north = 0.0;  // degrees, first row
    double west = 0.0;   // degrees, first column
    double step = 1.0;   // degrees between posts
    std::uint32_t rows = 0, cols = 0;
    std::vector<std::int16_t> heights;  // metres above the ellipsoid, row-major from north-west

    [[nodiscard]] bool empty() const noexcept { return heights.empty(); }
    [[nodiscard]] double south() const noexcept { return north - step * (rows - 1); }
    [[nodiscard]] double east() const noexcept { return west + step * (cols - 1); }
    // Bilinear height; nullopt outside the grid.
    [[nodiscard]] std::optional<double> height(double lat_deg, double lon_deg) const noexcept;
    // Bilinear height at the nearest point of the grid (clamped).
    [[nodiscard]] double height_clamped(double lat_deg, double lon_deg) const noexcept;
    // Mean of every post.
    [[nodiscard]] double mean() const noexcept;
};

// Read a .vbd file; false with a reason if it is not one.
bool read_backdrop(const std::filesystem::path& path, BackdropGrid& out, std::string& error);

}  // namespace viper::terrain
