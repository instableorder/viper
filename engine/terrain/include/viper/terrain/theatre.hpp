// A baked theatre database on disk (DR-12): its index, geoid grid, source
// table and a cache of decoded height tiles.
//
// Layout (written by tools/terrain/bake.py):
//   theatre.vtx    text index: bounds, sim level, tile ranges per level,
//                  source table
//   geoid.vgd      geoid undulation grid (mean sea level above the ellipsoid)
//   height/<z>/<x>/<y>.vht   height and material tiles
//   image/<z>/<x>/<y>.jpg    imagery tiles (renderer only, M5)
//   manifest.json, SHA256SUMS   provenance and checksums
//
// Tiles load synchronously on first use and stay in a bounded cache. Results
// never depend on what is cached, only on the files, so the sim stays
// deterministic however the cache is warmed (prefetch only saves time).
#pragma once

#include <viper/terrain/tile.hpp>

#include <array>
#include <cstdint>
#include <filesystem>
#include <map>
#include <memory>
#include <string>
#include <vector>

namespace viper::terrain {

struct SourceInfo {
    int id = 0;
    std::string title;
    std::string url;
    std::string licence;
};

// Geoid undulation grid, bilinear, clamped at its edges.
struct GeoidGrid {
    double north = 0.0;  // degrees, first row
    double west = 0.0;   // degrees, first column
    double step = 1.0;   // degrees
    std::uint32_t rows = 0, cols = 0;
    std::vector<float> values;  // metres, row-major from the north-west node

    [[nodiscard]] double undulation(double lat_deg, double lon_deg) const noexcept;
};

class Theatre {
public:
    // Opens the index and geoid. Returns false with a message if the
    // directory is not a theatre database this build can read.
    [[nodiscard]] bool open(const std::filesystem::path& dir, std::string& error);

    [[nodiscard]] const std::string& name() const noexcept { return name_; }
    [[nodiscard]] const std::filesystem::path& directory() const noexcept { return dir_; }
    // Theatre box in degrees.
    [[nodiscard]] double south() const noexcept { return south_; }
    [[nodiscard]] double north() const noexcept { return north_; }
    [[nodiscard]] double west() const noexcept { return west_; }
    [[nodiscard]] double east() const noexcept { return east_; }
    [[nodiscard]] int sim_level() const noexcept { return sim_level_; }
    // Lowest and highest ellipsoid heights anywhere in the theatre, metres.
    [[nodiscard]] double min_height() const noexcept { return min_height_; }
    [[nodiscard]] double max_height() const noexcept { return max_height_; }
    [[nodiscard]] const GeoidGrid& geoid() const noexcept { return geoid_; }
    [[nodiscard]] const std::vector<SourceInfo>& sources() const noexcept { return sources_; }
    [[nodiscard]] const std::vector<TileRect>& height_rects() const noexcept { return heights_; }
    // Imagery tile ranges (image/<z>/<x>/<y>.jpg), for the renderer.
    [[nodiscard]] const std::vector<TileRect>& image_rects() const noexcept { return images_; }
    // Sim levels present, finest first (sim_level and any finer detail levels).
    [[nodiscard]] const std::vector<int>& sim_levels() const noexcept { return sim_levels_; }

    [[nodiscard]] bool has_height_tile(const TileKey& k) const noexcept;

    // The decoded tile, loading it if needed; nullptr if the theatre has no
    // such tile or the file is unreadable (logged once).
    [[nodiscard]] const HeightTile* height_tile(const TileKey& k) const;

    void set_cache_capacity(std::size_t tiles) noexcept { capacity_ = tiles < 16 ? 16 : tiles; }
    [[nodiscard]] std::size_t cached_tiles() const noexcept { return cache_.size(); }
    [[nodiscard]] std::uint64_t tiles_loaded() const noexcept { return loads_; }

private:
    struct Entry {
        std::unique_ptr<HeightTile> tile;  // null: missing or bad
        std::uint64_t last_use = 0;
    };
    void evict() const;

    std::filesystem::path dir_;
    std::string name_;
    double south_ = 0, north_ = 0, west_ = 0, east_ = 0;
    int sim_level_ = 0;
    double min_height_ = 0, max_height_ = 0;
    GeoidGrid geoid_;
    std::vector<SourceInfo> sources_;
    std::vector<TileRect> heights_;
    std::vector<TileRect> images_;
    std::vector<int> sim_levels_;

    mutable std::map<TileKey, Entry> cache_;
    mutable std::uint64_t clock_ = 0;
    mutable std::uint64_t loads_ = 0;
    mutable std::array<const HeightTile*, 32> last_{};  // fast path: last tile per level
    std::size_t capacity_ = 1024;
};

}  // namespace viper::terrain
