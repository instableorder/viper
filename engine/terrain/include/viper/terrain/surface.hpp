// The baked base surface B of the terrain plan: Catmull-Rom bicubic
// interpolation of a level's posts. It passes through every post, so survey
// checks on posts still hold, and unlike the sim's triangles its slope is
// continuous, which is what lighting needs below the post spacing.
//
// Surface (below) adds the bounded detail D to it; the sim and the renderer
// both use that (terrain plan PR 4). Runway surfaces are applied by the
// environment service on top.
//
// Arithmetic is IEEE double without trigonometry, so results are the same
// on every platform for the same theatre files.
#pragma once

#include <viper/terrain/material.hpp>
#include <viper/terrain/theatre.hpp>
#include <viper/terrain/tile.hpp>

#include <array>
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

    // Low-level access, for Surface. The post at global post coordinates
    // (gx, gy) of a tile range, clamped to the range's edge posts.
    [[nodiscard]] double post(const TileRect& r, std::int64_t gx, std::int64_t gy) const;
    // The material of global cell (cx, cy), clamped to the range.
    [[nodiscard]] Material material(const TileRect& r, std::int64_t cx, std::int64_t cy) const;
    // The tile range of level z holding the tile under global post (px, py)
    // (a point on a tile's east or south edge also belongs to the tile
    // before); nullptr if none.
    [[nodiscard]] const TileRect* rect_at(int z, double px, double py) const;
    // The 4x4 posts gx - 1 .. gx + 2, gy - 1 .. gy + 2 of range r, as post()
    // gives them, read straight from one tile; false (out untouched) unless
    // they all lie inside one loaded tile of r away from its last post.
    // Then the tile's cells gx - 1 .. gx + 1 are in it too.
    struct PostBlock {
        double posts[4][4];
        const HeightTile* tile;
        int row, col;  // of post (gx, gy) in the tile
    };
    [[nodiscard]] bool block(const TileRect& r, std::int64_t gx, std::int64_t gy,
                             PostBlock& out) const;
    // A point placed on level z's posts: its range, the post (gx, gy) before
    // it and the position (u, v) in that cell, and once read its 4x4 posts.
    struct Located {
        int z = -1;
        const TileRect* rect = nullptr;
        std::int64_t gx = 0, gy = 0;
        double u = 0.0, v = 0.0;
        bool have_block = false;
        PostBlock block;
    };
    // false if level z has no tile at the point.
    [[nodiscard]] bool locate(int z, double lat_deg, double lon_deg, Located& at) const;
    // Reads at.block if it can (see block()); whether at has it.
    bool fill_block(Located& at) const;
    // height_at_level() of a located point.
    [[nodiscard]] double height_from(Located& at) const;
    // height(), also telling where the height came from (at.z == -1 never:
    // at is valid whenever a height is returned).
    [[nodiscard]] std::optional<double> height(double lat_deg, double lon_deg, int max_level,
                                               Located& at) const;

private:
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

// The detail D: fractal noise added where the ground is steep and of a kind
// that is rough (rock, scrub), so cliffs and ridges get sharp below the
// post spacing while gentle hills, fields, towns and runways stay as the
// data has them. These are the knobs; the defaults are the shipped look.
struct DetailParams {
    // Largest height change D can make, metres (the plan's bound).
    double amplitude_m = 6.0;
    // Slope of the base surface (degrees) where detail starts, and where it
    // reaches full amplitude; smooth in between.
    double slope_start_deg = 17.0;
    double slope_full_deg = 32.0;
    // Wavelengths: the longest, then halving, `octaves` of them (64 m down
    // to 4 m by default). Each octave's amplitude is proportional to its
    // wavelength, so all of them add about the same slope.
    double longest_m = 64.0;
    int octaves = 5;
    // How many of the longest octaves are ridged (sharp crests, round
    // valleys); the rest are plain gradient noise.
    int ridged_octaves = 2;
    // Amplitude factor per material (Material order), 0 to 1.
    std::array<double, kMaterialCount> material = {
        0.5,  // unknown
        0.0,  // water
        0.0,  // runway
        0.0,  // paved
        0.0,  // built
        1.0,  // bare: rock, sand, playa (playa is flat, so the slope mask keeps it clear)
        1.0,  // shrub: most Nevada mountainsides
        0.5,  // grass
        0.0,  // crop
        0.6,  // trees
        0.0,  // wetland
        0.6,  // snow
    };
};

// The surface function S = B + D of the terrain plan: one definition of the
// ground for the sim (environment service) and the renderer (height
// textures), so wheels, missiles and line of sight meet the ground that is
// drawn. D is bounded by DetailParams::amplitude_m and masked by the slope
// and material of the sim-level (coarsest sim level) posts, so it is the
// same whichever finer detail level B comes from.
//
// Like BaseSurface, IEEE double without library trigonometry: the same
// results on every platform for the same theatre files.
class Surface {
public:
    explicit Surface(const Theatre& theatre, const DetailParams& params = {});

    // S at a point (degrees), from the finest level at or above max_level
    // (as BaseSurface::height); nullopt where B has none. Detail octaves
    // shorter than min_wavelength_m are left out (the renderer's coarse
    // nodes cannot show them); the sim passes 0 and gets all of them.
    [[nodiscard]] std::optional<double> height(double lat_deg, double lon_deg, int max_level = 31,
                                               double min_wavelength_m = 0.0) const;

    // D alone at a point, and the 0..1 mask that scales it.
    [[nodiscard]] double detail(double lat_deg, double lon_deg,
                                double min_wavelength_m = 0.0) const;
    [[nodiscard]] double mask(double lat_deg, double lon_deg) const;

    // S on a grid of points (lats[j], lons[i]), row by row into out; NaN
    // where height() has none. Bit for bit what height() gives. If mask_out
    // is not empty it receives the mask per point (same layout).
    void grid(std::span<const double> lats, std::span<const double> lons, int max_level,
              double min_wavelength_m, std::span<double> out,
              std::span<double> mask_out = {}) const;

    [[nodiscard]] const BaseSurface& base() const noexcept { return base_; }
    [[nodiscard]] const DetailParams& params() const noexcept { return params_; }

private:
    // Inputs of the mask at one point: the 4x4 sim-level posts around its
    // cell, the 3x3 cells around it (material factors), and the position
    // in the cell.
    struct MaskInput {
        double posts[4][4];
        double factor[3][3];
        double u, v;
    };
    [[nodiscard]] double mask_from(const MaskInput& in) const noexcept;
    // mask() at a point located on the mask level.
    [[nodiscard]] double mask_at(BaseSurface::Located& at) const;
    // The mask at one post from its four neighbours' heights and the
    // material factors of its four cells.
    [[nodiscard]] double post_mask(double west, double east, double north, double south, double f00,
                                   double f01, double f10, double f11) const noexcept;
    [[nodiscard]] double noise(double lat_deg, double lon_deg, double min_wavelength_m) const;
    // grid() in two steps: the mask per point, then the noise where it is
    // above zero.
    void grid_mask(std::span<const double> lats, std::span<const double> lons,
                   std::span<double> mask_out) const;
    void add_noise(std::span<const double> lats, std::span<const double> lons,
                   double min_wavelength_m, std::span<const double> mask,
                   std::span<double> out) const;

    BaseSurface base_;
    DetailParams params_;
    int mask_level_;
    double m_per_deg_lat_, m_per_deg_lon_;  // at the theatre's middle latitude
    double tan_start_, tan_full_;
    double post_dx_m_, post_dy_m_;  // mask-level post spacing, metres
    double octave_sum_;             // sum of all octave amplitudes
};

}  // namespace viper::terrain
