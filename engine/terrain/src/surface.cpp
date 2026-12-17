#include <viper/terrain/surface.hpp>

#include <algorithm>
#include <cmath>
#include <limits>

namespace viper::terrain {

double BaseSurface::post(const TileRect& r, std::int64_t gx, std::int64_t gy) const {
    // Posts of the rectangle run from x0 * kCells to (x1 + 1) * kCells; a
    // tile's last post repeats its neighbour's first, so the last post of
    // the rectangle is taken from the last tile.
    const std::int64_t lo_x = std::int64_t{r.x0} * kCells;
    const std::int64_t hi_x = (std::int64_t{r.x1} + 1) * kCells;
    const std::int64_t lo_y = std::int64_t{r.y0} * kCells;
    const std::int64_t hi_y = (std::int64_t{r.y1} + 1) * kCells;
    gx = std::clamp(gx, lo_x, hi_x);
    gy = std::clamp(gy, lo_y, hi_y);
    auto tx = static_cast<std::uint32_t>(gx / kCells);
    auto ty = static_cast<std::uint32_t>(gy / kCells);
    int col = static_cast<int>(gx % kCells);
    int row = static_cast<int>(gy % kCells);
    if (tx > r.x1) {
        tx = r.x1;
        col = kCells;
    }
    if (ty > r.y1) {
        ty = r.y1;
        row = kCells;
    }
    const HeightTile* t = theatre_->height_tile({r.z, tx, ty});
    return t != nullptr ? t->height(row, col) : 0.0;
}

const TileRect* BaseSurface::rect_at(int z, double px, double py) const {
    const auto kx = static_cast<std::uint32_t>(px / kCells);
    const auto ky = static_cast<std::uint32_t>(py / kCells);
    const bool on_x = kx > 0 && px == kx * double{kCells};
    const bool on_y = ky > 0 && py == ky * double{kCells};
    const auto z32 = static_cast<std::uint32_t>(z);
    for (const TileRect& r : theatre_->height_rects()) {
        if (r.contains({z32, kx, ky}) || (on_x && r.contains({z32, kx - 1, ky})) ||
            (on_y && r.contains({z32, kx, ky - 1})) ||
            (on_x && on_y && r.contains({z32, kx - 1, ky - 1}))) {
            return &r;
        }
    }
    return nullptr;
}

std::optional<double> BaseSurface::height_at_level(int z, double lat_deg, double lon_deg) const {
    const double span = span_deg(z);
    const double fx = (lon_deg + 180.0) / span * kCells;  // global post coordinates
    const double fy = (90.0 - lat_deg) / span * kCells;
    if (!(fx >= 0.0) || !(fy >= 0.0)) {
        return std::nullopt;
    }
    const double px = std::floor(fx);
    const double py = std::floor(fy);
    const TileRect* rect = rect_at(z, px, py);
    if (rect == nullptr) {
        return std::nullopt;
    }
    const auto gx = static_cast<std::int64_t>(px);
    const auto gy = static_cast<std::int64_t>(py);
    const double u = fx - px;
    const double v = fy - py;
    if (u == 0.0 && v == 0.0) {
        return post(*rect, gx, gy);  // on a post: exact, and the common case for coarse nodes
    }
    const CubicWeights wu = catmull_rom(u);
    const CubicWeights wv = catmull_rom(v);
    double h = 0.0;
    for (int j = 0; j < 4; ++j) {
        double row = 0.0;
        for (int i = 0; i < 4; ++i) {
            row += wu.w[i] * post(*rect, gx - 1 + i, gy - 1 + j);
        }
        h += wv.w[j] * row;
    }
    return h;
}

std::vector<int> BaseSurface::levels(int max_level) const {
    std::vector<int> out;
    int coarsest_sim = 31;
    for (const int z : theatre_->sim_levels()) {  // finest first
        coarsest_sim = std::min(coarsest_sim, z);
        if (z <= max_level) {
            out.push_back(z);
        }
    }
    // Below the sim levels: the coarser pyramid levels the renderer uses.
    for (int z = std::min(max_level, coarsest_sim - 1); z >= 0; --z) {
        out.push_back(z);
    }
    return out;
}

std::optional<double> BaseSurface::height(double lat_deg, double lon_deg, int max_level) const {
    for (const int z : levels(max_level)) {
        if (auto h = height_at_level(z, lat_deg, lon_deg)) {
            return h;
        }
    }
    return std::nullopt;
}

void BaseSurface::grid(std::span<const double> lats, std::span<const double> lons, int max_level,
                       std::span<double> out) const {
    const std::size_t nx = lons.size();
    const std::size_t ny = lats.size();
    const auto per_point = [&] {
        for (std::size_t j = 0; j < ny; ++j) {
            for (std::size_t i = 0; i < nx; ++i) {
                out[j * nx + i] = height(lats[j], lons[i], max_level)
                                      .value_or(std::numeric_limits<double>::quiet_NaN());
            }
        }
    };
    if (nx == 0 || ny == 0) {
        return;
    }
    const auto [lat_lo, lat_hi] = std::minmax_element(lats.begin(), lats.end());
    const auto [lon_lo, lon_hi] = std::minmax_element(lons.begin(), lons.end());
    for (const int z : levels(max_level)) {
        const double span = span_deg(z);
        const double x0 = std::floor((*lon_lo + 180.0) / span * kCells);
        const double x1 = std::floor((*lon_hi + 180.0) / span * kCells);
        const double y0 = std::floor((90.0 - *lat_hi) / span * kCells);
        const double y1 = std::floor((90.0 - *lat_lo) / span * kCells);
        if (!(x0 >= 0.0) || !(y0 >= 0.0)) {
            per_point();
            return;
        }
        const TileRect* r00 = rect_at(z, x0, y0);
        const TileRect* r11 = rect_at(z, x1, y1);
        const TileRect* r01 = rect_at(z, x1, y0);
        const TileRect* r10 = rect_at(z, x0, y1);
        if (r00 == nullptr && r11 == nullptr && r01 == nullptr && r10 == nullptr) {
            // No corner here; if the level holds no tile inside the grid at
            // all, the next level decides, else points differ in level.
            bool inside = false;
            for (const TileRect& r : theatre_->height_rects()) {
                const auto rz = static_cast<int>(r.z);
                if (rz == z && (r.x1 + 1.0) * kCells >= x0 && r.x0 * double{kCells} <= x1 &&
                    (r.y1 + 1.0) * kCells >= y0 && r.y0 * double{kCells} <= y1) {
                    inside = true;
                }
            }
            if (!inside) {
                continue;
            }
            per_point();
            return;
        }
        if (r00 != r11 || r00 != r01 || r00 != r10) {
            per_point();  // the grid straddles the edge of this level's tiles
            return;
        }
        const TileRect& rect = *r00;
        // Posts the grid needs, with the cubic's one-post margin.
        const auto gx0 = static_cast<std::int64_t>(x0) - 1;
        const auto gy0 = static_cast<std::int64_t>(y0) - 1;
        const auto w = static_cast<std::size_t>(x1 - x0) + 4;
        const auto h = static_cast<std::size_t>(y1 - y0) + 4;
        std::vector<double> posts(w * h);
        for (std::size_t j = 0; j < h; ++j) {
            for (std::size_t i = 0; i < w; ++i) {
                posts[j * w + i] = post(rect, gx0 + static_cast<std::int64_t>(i),
                                        gy0 + static_cast<std::int64_t>(j));
            }
        }
        struct Axis {
            std::size_t at;  // first of the four posts, in the local array
            CubicWeights w;
            bool on_post;
        };
        std::vector<Axis> ax(nx);
        std::vector<Axis> ay(ny);
        for (std::size_t i = 0; i < nx; ++i) {
            const double f = (lons[i] + 180.0) / span * kCells;
            const double p = std::floor(f);
            ax[i] = {static_cast<std::size_t>(static_cast<std::int64_t>(p) - 1 - gx0),
                     catmull_rom(f - p), f == p};
        }
        for (std::size_t j = 0; j < ny; ++j) {
            const double f = (90.0 - lats[j]) / span * kCells;
            const double p = std::floor(f);
            ay[j] = {static_cast<std::size_t>(static_cast<std::int64_t>(p) - 1 - gy0),
                     catmull_rom(f - p), f == p};
        }
        // The same sums in the same order as height_at_level().
        for (std::size_t j = 0; j < ny; ++j) {
            const Axis& b = ay[j];
            for (std::size_t i = 0; i < nx; ++i) {
                const Axis& a = ax[i];
                if (a.on_post && b.on_post) {
                    out[j * nx + i] = posts[(b.at + 1) * w + a.at + 1];
                    continue;
                }
                double sum = 0.0;
                for (std::size_t r = 0; r < 4; ++r) {
                    const double* row = &posts[(b.at + r) * w + a.at];
                    double s = 0.0;
                    for (std::size_t c = 0; c < 4; ++c) {
                        s += a.w.w[c] * row[c];
                    }
                    sum += b.w.w[r] * s;
                }
                out[j * nx + i] = sum;
            }
        }
        return;
    }
    per_point();  // no level at all: NaN everywhere
}

}  // namespace viper::terrain
