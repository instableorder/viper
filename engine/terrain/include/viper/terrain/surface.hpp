// The baked base surface B of the terrain plan: Catmull-Rom bicubic
// interpolation of a level's posts. It passes through every post, so survey
// checks on posts still hold, and unlike the sim's triangles its slope is
// continuous, which is what lighting needs below the post spacing.
//
// The renderer fills its height textures from this (terrain plan PR 3). The
// sim keeps its triangles until the surface function S = B + D replaces them
// (PR 4); runway surfaces are applied by the environment service on top.
//
// Arithmetic is IEEE double without trigonometry, so results are the same
// on every platform for the same theatre files.
#pragma once

#include <viper/terrain/theatre.hpp>
#include <viper/terrain/tile.hpp>

#include <optional>
#include <span>
#include <vector>

namespace viper::terrain {

class BaseSurface {
public:
    explicit BaseSurface(const Theatre& theatre) : theatre_(&theatre) {}

    // Height above the ellipsoid (m) at a point in degrees from the posts of
    // level z; nullopt if the theatre has no level-z tile there. Near the
    // edge of a level's tile range the missing posts repeat the edge posts.
    [[nodiscard]] std::optional<double> height_at_level(int z, double lat_deg,
                                                        double lon_deg) const;

    // From the finest level at or above (coarser than or equal to) max_level
    // that has a tile at the point; nullopt if none has.
    [[nodiscard]] std::optional<double> height(double lat_deg, double lon_deg,
                                               int max_level = 31) const;

    // The same heights on a grid of points (lats[j], lons[i]), row by row
    // into out (lats.size() * lons.size()); NaN where height() has none.
    // Bit for bit what height() gives, much faster: where one tile range of
    // the chosen level covers the whole grid, each post is read once and the
    // weights are computed once per row and column.
    void grid(std::span<const double> lats, std::span<const double> lons, int max_level,
              std::span<double> out) const;

    [[nodiscard]] const Theatre& theatre() const noexcept { return *theatre_; }

private:
    [[nodiscard]] double post(const TileRect& r, std::int64_t gx, std::int64_t gy) const;
    // The tile range of level z holding the tile under global post (px, py)
    // (a point on a tile's east or south edge also belongs to the tile
    // before); nullptr if none.
    [[nodiscard]] const TileRect* rect_at(int z, double px, double py) const;
    // Levels height() tries, in its order.
    [[nodiscard]] std::vector<int> levels(int max_level) const;

    const Theatre* theatre_;
};

// Catmull-Rom weights for the four posts around a point t (0..1) between
// the middle two.
struct CubicWeights {
    double w[4];
};
[[nodiscard]] constexpr CubicWeights catmull_rom(double t) noexcept {
    const double t2 = t * t;
    const double t3 = t2 * t;
    return {{0.5 * (-t3 + 2.0 * t2 - t), 0.5 * (3.0 * t3 - 5.0 * t2 + 2.0),
             0.5 * (-3.0 * t3 + 4.0 * t2 + t), 0.5 * (t3 - t2)}};
}

}  // namespace viper::terrain
