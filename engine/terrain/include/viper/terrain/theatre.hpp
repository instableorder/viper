// A baked theatre database on disk (DR-12): its index, geoid grid, source
// table and a cache of decoded height tiles.
//
// Layout (written by tools/terrain/bake.py):
//   theatre.vtx    text index: bounds, sim level, tile ranges per level,
//                  source table
//   geoid.vgd      geoid undulation grid (mean sea level above the ellipsoid)
//   height/<z>/<x>/<y>.vht   height and material tiles (format 1)
//   image/<z>/<x>/<y>.jpg    imagery tiles (renderer only, M5; format 1)
//   height/<z>.vpk, image/<z>.vpk   the same tiles, one pack per level
//                  (format 2, pack.hpp)
//   backdrop.vbd   coarse heights beyond the box (optional, backdrop.hpp)
//   manifest.json, SHA256SUMS   provenance and checksums
//
// Tiles load synchronously on first use and stay in a bounded cache. Results
// never depend on what is cached, only on the files, so the sim stays
// deterministic however the cache is warmed (prefetch only saves time).
#pragma once

#include <viper/terrain/backdrop.hpp>
#include <viper/terrain/pack.hpp>
#include <viper/terrain/tile.hpp>

#include <array>
#include <cstdint>
#include <filesystem>
#include <map>
#include <memory>
#include <span>
#include <string>
#include <vector>

namespace viper::terrain {

struct SourceInfo {
    int id = 0;
    std::string title;
    std::string url;
    std::string licence;
};

// A runway the bake flattened into the heights (tools/terrain/viper_terrain/
// airfields.py, listed in manifest.json): a straight strip between two
// thresholds, its surface linear between the published threshold elevations
// and level across, over the paved width plus a shoulder and overruns, then
// blended back to the terrain with a smoothstep. The terrain service
// rebuilds that surface exactly, because the stored heights are quantized to
// 1/16 m: on a sloping runway they form steps a rolling jet feels as bumps.
struct RunwayInfo {
    std::string airport;
    std::string ident;
    double lat[2] = {0, 0};  // thresholds, degrees
    double lon[2] = {0, 0};
    double elev_ft[2] = {0, 0};  // threshold elevations above mean sea level, feet
    double width_ft = 0.0;
    double shoulder_m = 15.0;
    double overrun_m = 60.0;
    double blend_m = 120.0;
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
    // Theatre format: 1 loose tile files, 2 one pack file per level.
    [[nodiscard]] int format() const noexcept { return format_; }
    // Imagery tiles are BC7 (.vbc, tile.hpp) rather than JPEG ("image_codec
    // bc7" in the index; format 2 only).
    [[nodiscard]] bool image_bc7() const noexcept { return image_bc7_; }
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
    // Heights beyond the box for the renderer's horizon ("backdrop" line);
    // empty if the theatre has none. Not used by the sim.
    [[nodiscard]] const BackdropGrid& backdrop() const noexcept { return backdrop_; }
    // Runways flattened by the bake (from manifest.json; empty if it has none).
    [[nodiscard]] const std::vector<RunwayInfo>& runways() const noexcept { return runways_; }
    [[nodiscard]] const std::vector<TileRect>& height_rects() const noexcept { return heights_; }
    // The height tile ranges of one level (pointers into height_rects()).
    [[nodiscard]] std::span<const TileRect* const> height_rects(int z) const noexcept {
        return z >= 0 && static_cast<std::size_t>(z) < rects_by_level_.size()
                   ? std::span<const TileRect* const>(rects_by_level_[static_cast<std::size_t>(z)])
                   : std::span<const TileRect* const>{};
    }
    // Imagery tile ranges, for the renderer.
    [[nodiscard]] const std::vector<TileRect>& image_rects() const noexcept { return images_; }
    // Sim levels present, finest first (sim_level and any finer detail levels).
    [[nodiscard]] const std::vector<int>& sim_levels() const noexcept { return sim_levels_; }

    [[nodiscard]] bool has_height_tile(const TileKey& k) const noexcept;

    // The decoded tile, loading it if needed; nullptr if the theatre has no
    // such tile or the file is unreadable (logged once).
    [[nodiscard]] const HeightTile* height_tile(const TileKey& k) const;

    // An imagery tile's encoded bytes (JPEG or .vbc), from its pack or loose file;
    // false if there is none. Not cached.
    [[nodiscard]] bool image_bytes(const TileKey& k, std::vector<std::uint8_t>& out) const;

    void set_cache_capacity(std::size_t tiles) noexcept { capacity_ = tiles < 16 ? 16 : tiles; }
    [[nodiscard]] std::size_t cached_tiles() const noexcept { return cache_.size(); }
    [[nodiscard]] std::uint64_t tiles_loaded() const noexcept { return loads_; }

private:
    struct Entry {
        std::unique_ptr<HeightTile> tile;  // null: missing or bad
        std::uint64_t last_use = 0;
    };
    void evict() const;
    // A tile's bytes from height/ or image/ in this theatre's format.
    bool tile_bytes(const char* kind, const char* ext, const TileKey& k,
                    std::vector<std::uint8_t>& out, std::string& where) const;

    // Packs opened on first use, per kind and level; null: none or bad.
    mutable std::map<std::uint32_t, std::unique_ptr<PackFile>> height_packs_;
    mutable std::map<std::uint32_t, std::unique_ptr<PackFile>> image_packs_;
    int format_ = 1;
    bool image_bc7_ = false;

    std::filesystem::path dir_;
    std::string name_;
    double south_ = 0, north_ = 0, west_ = 0, east_ = 0;
    int sim_level_ = 0;
    double min_height_ = 0, max_height_ = 0;
    GeoidGrid geoid_;
    BackdropGrid backdrop_;
    std::vector<SourceInfo> sources_;
    std::vector<RunwayInfo> runways_;
    std::vector<TileRect> heights_;
    std::vector<TileRect> images_;
    std::vector<int> sim_levels_;

    mutable std::map<TileKey, Entry> cache_;
    mutable std::uint64_t clock_ = 0;
    mutable std::uint64_t loads_ = 0;
    mutable std::array<const HeightTile*, 32> last_{};  // fast path: last tile per level
    // Second fast path: recently used entries, direct-mapped by key (cleared
    // on eviction). Queries along a ray or across a node hop between a few
    // tiles of several levels, which last_ alone keeps missing.
    struct Recent {
        TileKey key{};
        Entry* entry = nullptr;
    };
    static constexpr std::size_t kRecent = 256;
    mutable std::array<Recent, kRecent> recent_{};
    std::array<std::vector<const TileRect*>, 32> rects_by_level_;
    std::size_t capacity_ = 1024;
};

}  // namespace viper::terrain
