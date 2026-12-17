#include <viper/core/dmath.hpp>
#include <viper/terrain/surface.hpp>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>

namespace viper::terrain {

namespace dm = core::dm;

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

Material BaseSurface::material(const TileRect& r, std::int64_t cx, std::int64_t cy) const {
    cx = std::clamp(cx, std::int64_t{r.x0} * kCells, (std::int64_t{r.x1} + 1) * kCells - 1);
    cy = std::clamp(cy, std::int64_t{r.y0} * kCells, (std::int64_t{r.y1} + 1) * kCells - 1);
    const HeightTile* t = theatre_->height_tile(
        {r.z, static_cast<std::uint32_t>(cx / kCells), static_cast<std::uint32_t>(cy / kCells)});
    return t != nullptr
               ? t->material_at(static_cast<int>(cy % kCells), static_cast<int>(cx % kCells))
               : Material::Unknown;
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

// ---------------------------------------------------------------------------
// Surface: S = B + D.

namespace {

constexpr double kDegToRad = dm::kPi / 180.0;

// splitmix64: a well-mixed hash of a lattice point and an octave.
constexpr std::uint64_t mix(std::uint64_t x) noexcept {
    x += 0x9e3779b97f4a7c15ULL;
    x = (x ^ (x >> 30U)) * 0xbf58476d1ce4e5b9ULL;
    x = (x ^ (x >> 27U)) * 0x94d049bb133111ebULL;
    return x ^ (x >> 31U);
}

constexpr double kS = 0.70710678118654752440;
constexpr double kGradX[8] = {1.0, -1.0, 0.0, 0.0, kS, -kS, kS, -kS};
constexpr double kGradY[8] = {0.0, 0.0, 1.0, -1.0, kS, kS, -kS, -kS};

double corner(std::int64_t ix, std::int64_t iy, std::uint64_t seed, double dx, double dy) noexcept {
    const std::uint64_t h = mix(static_cast<std::uint64_t>(ix) * 0x8da6b343ULL ^
                                mix(static_cast<std::uint64_t>(iy) ^ seed));
    const auto g = static_cast<std::size_t>(h >> 61U);
    return kGradX[g] * dx + kGradY[g] * dy;
}

constexpr double fade(double t) noexcept {
    return t * t * t * (t * (t * 6.0 - 15.0) + 10.0);
}

// 2D gradient noise (C2 between lattice cells), scaled to about -1..1.
double gradient_noise(double x, double y, std::uint64_t seed) noexcept {
    const double fx = std::floor(x);
    const double fy = std::floor(y);
    const auto ix = static_cast<std::int64_t>(fx);
    const auto iy = static_cast<std::int64_t>(fy);
    const double tx = x - fx;
    const double ty = y - fy;
    const double n00 = corner(ix, iy, seed, tx, ty);
    const double n10 = corner(ix + 1, iy, seed, tx - 1.0, ty);
    const double n01 = corner(ix, iy + 1, seed, tx, ty - 1.0);
    const double n11 = corner(ix + 1, iy + 1, seed, tx - 1.0, ty - 1.0);
    const double u = fade(tx);
    const double v = fade(ty);
    const double a = n00 + u * (n10 - n00);
    const double b = n01 + u * (n11 - n01);
    return std::clamp((a + v * (b - a)) * 1.41421356237309504880, -1.0, 1.0);
}

// Mean of 1 - 2|n| over the plane, so ridged octaves do not lift the ground
// on average (measured over 4 million points; the unit test checks it).
constexpr double kRidgedMean = 0.502;

constexpr double smoothstep(double a, double b, double x) noexcept {
    const double t = std::clamp((x - a) / (b - a), 0.0, 1.0);
    return t * t * (3.0 - 2.0 * t);
}

}  // namespace

Surface::Surface(const Theatre& theatre, const DetailParams& params)
    : base_(theatre), params_(params), mask_level_(theatre.sim_level()) {
    // Metres per degree at the middle latitude of the mask level's tiles
    // (the noise lattice is fixed per theatre, so it is the same for any
    // query order).
    double lo = 90.0;
    double hi = -90.0;
    for (const TileRect& r : theatre.height_rects()) {
        if (static_cast<int>(r.z) == mask_level_) {
            const double span = span_deg(mask_level_);
            hi = std::max(hi, 90.0 - r.y0 * span);
            lo = std::min(lo, 90.0 - (r.y1 + 1.0) * span);
        }
    }
    const double mid = hi >= lo ? 0.5 * (lo + hi) : 0.0;
    const double sl = dm::sin(mid * kDegToRad);
    const double w = std::sqrt(1.0 - 6.69437999014e-3 * sl * sl);  // WGS-84 e^2
    constexpr double kA = 6378137.0;
    m_per_deg_lat_ = kDegToRad * kA * (1.0 - 6.69437999014e-3) / (w * w * w);
    m_per_deg_lon_ = kDegToRad * kA / w * dm::cos(mid * kDegToRad);
    tan_start_ = dm::tan(params_.slope_start_deg * kDegToRad);
    tan_full_ = dm::tan(params_.slope_full_deg * kDegToRad);
    const double post_deg = span_deg(mask_level_) / kCells;
    post_dx_m_ = post_deg * m_per_deg_lon_;
    post_dy_m_ = post_deg * m_per_deg_lat_;
    octave_sum_ = 0.0;
    for (int i = 0; i < params_.octaves; ++i) {
        octave_sum_ += params_.longest_m / static_cast<double>(1 << i);
    }
}

double Surface::mask_from(const MaskInput& in) const noexcept {
    double m[2][2];
    for (int j = 1; j <= 2; ++j) {
        for (int i = 1; i <= 2; ++i) {
            const double gx = (in.posts[j][i + 1] - in.posts[j][i - 1]) / (2.0 * post_dx_m_);
            const double gy = (in.posts[j + 1][i] - in.posts[j - 1][i]) / (2.0 * post_dy_m_);
            const double slope = smoothstep(tan_start_, tan_full_, std::sqrt(gx * gx + gy * gy));
            const double f = 0.25 * (in.factor[j - 1][i - 1] + in.factor[j - 1][i] +
                                     in.factor[j][i - 1] + in.factor[j][i]);
            m[j - 1][i - 1] = slope * f;
        }
    }
    const double a = m[0][0] + in.u * (m[0][1] - m[0][0]);
    const double b = m[1][0] + in.u * (m[1][1] - m[1][0]);
    return a + in.v * (b - a);
}

double Surface::mask(double lat_deg, double lon_deg) const {
    const double span = span_deg(mask_level_);
    const double fx = (lon_deg + 180.0) / span * kCells;
    const double fy = (90.0 - lat_deg) / span * kCells;
    if (!(fx >= 0.0) || !(fy >= 0.0)) {
        return 0.0;
    }
    const double px = std::floor(fx);
    const double py = std::floor(fy);
    const TileRect* rect = base_.rect_at(mask_level_, px, py);
    if (rect == nullptr) {
        return 0.0;
    }
    const auto gx = static_cast<std::int64_t>(px);
    const auto gy = static_cast<std::int64_t>(py);
    MaskInput in{};
    for (int j = 0; j < 4; ++j) {
        for (int i = 0; i < 4; ++i) {
            in.posts[j][i] = base_.post(*rect, gx - 1 + i, gy - 1 + j);
        }
    }
    for (int j = 0; j < 3; ++j) {
        for (int i = 0; i < 3; ++i) {
            in.factor[j][i] = params_.material[static_cast<std::size_t>(
                base_.material(*rect, gx - 1 + i, gy - 1 + j))];
        }
    }
    in.u = fx - px;
    in.v = fy - py;
    return mask_from(in);
}

double Surface::noise(double lat_deg, double lon_deg, double min_wavelength_m) const {
    const double x = lon_deg * m_per_deg_lon_;
    const double y = lat_deg * m_per_deg_lat_;
    double sum = 0.0;
    for (int i = 0; i < params_.octaves; ++i) {
        const double lambda = params_.longest_m / static_cast<double>(1 << i);
        if (lambda < min_wavelength_m) {
            break;
        }
        const double n =
            gradient_noise(x / lambda, y / lambda,
                           mix(std::uint64_t{0x5eed0000U} + static_cast<std::uint64_t>(i)));
        const double o = i < params_.ridged_octaves ? 1.0 - 2.0 * std::abs(n) - kRidgedMean : n;
        sum += lambda * o;
    }
    return std::clamp(sum / octave_sum_, -1.0, 1.0);
}

double Surface::detail(double lat_deg, double lon_deg, double min_wavelength_m) const {
    const double m = mask(lat_deg, lon_deg);
    if (!(m > 0.0)) {
        return 0.0;
    }
    return params_.amplitude_m * m * noise(lat_deg, lon_deg, min_wavelength_m);
}

std::optional<double> Surface::height(double lat_deg, double lon_deg, int max_level,
                                      double min_wavelength_m) const {
    std::optional<double> h = base_.height(lat_deg, lon_deg, max_level);
    if (h) {
        *h += detail(lat_deg, lon_deg, min_wavelength_m);
    }
    return h;
}

void Surface::grid(std::span<const double> lats, std::span<const double> lons, int max_level,
                   double min_wavelength_m, std::span<double> out,
                   std::span<double> mask_out) const {
    base_.grid(lats, lons, max_level, out);
    const std::size_t nx = lons.size();
    const std::size_t ny = lats.size();
    if (nx == 0 || ny == 0) {
        return;
    }
    // Detail octaves left: if the longest is shorter than min_wavelength_m
    // there is nothing to add (coarse nodes); the mask is still reported.
    const bool any_octave = params_.octaves > 0 && params_.longest_m >= min_wavelength_m;
    const auto add = [&](std::size_t j, std::size_t i, double m) {
        const std::size_t k = j * nx + i;
        if (!mask_out.empty()) {
            mask_out[k] = m;
        }
        if (any_octave && m > 0.0 && !std::isnan(out[k])) {
            out[k] += params_.amplitude_m * m * noise(lats[j], lons[i], min_wavelength_m);
        }
    };
    const auto per_point = [&] {
        for (std::size_t j = 0; j < ny; ++j) {
            for (std::size_t i = 0; i < nx; ++i) {
                add(j, i, mask(lats[j], lons[i]));
            }
        }
    };
    if (!any_octave && mask_out.empty()) {
        return;
    }
    // Gather the mask level's posts and materials once if one tile range
    // covers the grid (the usual case), else go point by point.
    const double span = span_deg(mask_level_);
    const auto [lat_lo, lat_hi] = std::minmax_element(lats.begin(), lats.end());
    const auto [lon_lo, lon_hi] = std::minmax_element(lons.begin(), lons.end());
    const double x0 = std::floor((*lon_lo + 180.0) / span * kCells);
    const double x1 = std::floor((*lon_hi + 180.0) / span * kCells);
    const double y0 = std::floor((90.0 - *lat_hi) / span * kCells);
    const double y1 = std::floor((90.0 - *lat_lo) / span * kCells);
    if (!(x0 >= 0.0) || !(y0 >= 0.0)) {
        per_point();
        return;
    }
    const TileRect* r00 = base_.rect_at(mask_level_, x0, y0);
    if (r00 == nullptr || r00 != base_.rect_at(mask_level_, x1, y1) ||
        r00 != base_.rect_at(mask_level_, x1, y0) || r00 != base_.rect_at(mask_level_, x0, y1)) {
        per_point();
        return;
    }
    const TileRect& rect = *r00;
    const auto gx0 = static_cast<std::int64_t>(x0) - 1;
    const auto gy0 = static_cast<std::int64_t>(y0) - 1;
    const auto w = static_cast<std::size_t>(x1 - x0) + 4;
    const auto h = static_cast<std::size_t>(y1 - y0) + 4;
    std::vector<double> posts(w * h);
    std::vector<double> factor(w * h);  // cells gx0.., gy0.. (one fewer used per side)
    for (std::size_t j = 0; j < h; ++j) {
        for (std::size_t i = 0; i < w; ++i) {
            const std::int64_t gx = gx0 + static_cast<std::int64_t>(i);
            const std::int64_t gy = gy0 + static_cast<std::int64_t>(j);
            posts[j * w + i] = base_.post(rect, gx, gy);
            factor[j * w + i] =
                params_.material[static_cast<std::size_t>(base_.material(rect, gx, gy))];
        }
    }
    MaskInput in{};
    for (std::size_t j = 0; j < ny; ++j) {
        const double fy = (90.0 - lats[j]) / span * kCells;
        const double py = std::floor(fy);
        const auto by = static_cast<std::size_t>(static_cast<std::int64_t>(py) - 1 - gy0);
        in.v = fy - py;
        for (std::size_t i = 0; i < nx; ++i) {
            const double fx = (lons[i] + 180.0) / span * kCells;
            const double px = std::floor(fx);
            const auto bx = static_cast<std::size_t>(static_cast<std::int64_t>(px) - 1 - gx0);
            in.u = fx - px;
            for (std::size_t r = 0; r < 4; ++r) {
                for (std::size_t c = 0; c < 4; ++c) {
                    in.posts[r][c] = posts[(by + r) * w + bx + c];
                }
            }
            for (std::size_t r = 0; r < 3; ++r) {
                for (std::size_t c = 0; c < 3; ++c) {
                    in.factor[r][c] = factor[(by + r) * w + bx + c];
                }
            }
            add(j, i, mask_from(in));
        }
    }
}

}  // namespace viper::terrain
