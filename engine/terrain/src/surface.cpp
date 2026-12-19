#include <viper/core/dmath.hpp>
#include <viper/terrain/surface.hpp>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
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
    for (const TileRect* r : theatre_->height_rects(z)) {
        if (r->contains({z32, kx, ky}) || (on_x && r->contains({z32, kx - 1, ky})) ||
            (on_y && r->contains({z32, kx, ky - 1})) ||
            (on_x && on_y && r->contains({z32, kx - 1, ky - 1}))) {
            return r;
        }
    }
    return nullptr;
}

bool BaseSurface::locate(int z, double lat_deg, double lon_deg, Located& at) const {
    const double span = span_deg(z);
    const double fx = (lon_deg + 180.0) / span * kCells;  // global post coordinates
    const double fy = (90.0 - lat_deg) / span * kCells;
    if (!(fx >= 0.0) || !(fy >= 0.0)) {
        return false;
    }
    const double px = std::floor(fx);
    const double py = std::floor(fy);
    const TileRect* rect = rect_at(z, px, py);
    if (rect == nullptr) {
        return false;
    }
    at.z = z;
    at.rect = rect;
    at.gx = static_cast<std::int64_t>(px);
    at.gy = static_cast<std::int64_t>(py);
    at.u = fx - px;
    at.v = fy - py;
    at.have_block = false;
    return true;
}

bool BaseSurface::fill_block(Located& at) const {
    if (!at.have_block) {
        at.have_block = block(*at.rect, at.gx, at.gy, at.block);
    }
    return at.have_block;
}

double BaseSurface::height_from(Located& at) const {
    if (at.u == 0.0 && at.v == 0.0) {
        return post(*at.rect, at.gx,
                    at.gy);  // on a post: exact, and the common case for coarse nodes
    }
    const CubicWeights wu = catmull_rom(at.u);
    const CubicWeights wv = catmull_rom(at.v);
    double p[4][4];
    if (fill_block(at)) {
        std::memcpy(p, at.block.posts, sizeof p);
    } else {
        for (int j = 0; j < 4; ++j) {
            for (int i = 0; i < 4; ++i) {
                p[j][i] = post(*at.rect, at.gx - 1 + i, at.gy - 1 + j);
            }
        }
    }
    double h = 0.0;
    for (int j = 0; j < 4; ++j) {
        double row = 0.0;
        for (int i = 0; i < 4; ++i) {
            row += wu.w[i] * p[j][i];
        }
        h += wv.w[j] * row;
    }
    return h;
}

std::optional<double> BaseSurface::height_at_level(int z, double lat_deg, double lon_deg) const {
    Located at;
    if (!locate(z, lat_deg, lon_deg, at)) {
        return std::nullopt;
    }
    return height_from(at);
}

bool BaseSurface::block(const TileRect& r, std::int64_t gx, std::int64_t gy, PostBlock& out) const {
    if (gx < 0 || gy < 0) {
        return false;
    }
    const std::int64_t tx = gx / kCells;
    const std::int64_t ty = gy / kCells;
    const auto col = static_cast<int>(gx - tx * kCells);
    const auto row = static_cast<int>(gy - ty * kCells);
    // Posts col - 1 .. col + 2 and cells col - 1 .. col + 1 all in this
    // tile, and none on its last post (post() takes a tile's last post from
    // the next tile when the range has one).
    if (col < 1 || col > kCells - 3 || row < 1 || row > kCells - 3) {
        return false;
    }
    const TileKey k{r.z, static_cast<std::uint32_t>(tx), static_cast<std::uint32_t>(ty)};
    if (!r.contains(k)) {
        return false;
    }
    const HeightTile* t = theatre_->height_tile(k);
    if (t == nullptr) {
        return false;
    }
    for (int j = 0; j < 4; ++j) {
        for (int i = 0; i < 4; ++i) {
            out.posts[j][i] = t->height(row - 1 + j, col - 1 + i);
        }
    }
    out.tile = t;
    out.row = row;
    out.col = col;
    return true;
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
    Located at;
    return height(lat_deg, lon_deg, max_level, at);
}

std::optional<double> BaseSurface::height(double lat_deg, double lon_deg, int max_level,
                                          Located& at) const {
    // levels(max_level) without building the list: this is the sim's query.
    int coarsest_sim = 31;
    for (const int z : theatre_->sim_levels()) {  // finest first
        coarsest_sim = std::min(coarsest_sim, z);
        if (z <= max_level && locate(z, lat_deg, lon_deg, at)) {
            return height_from(at);
        }
    }
    for (int z = std::min(max_level, coarsest_sim - 1); z >= 0; --z) {
        if (locate(z, lat_deg, lon_deg, at)) {
            return height_from(at);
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

// Gradient index (0..7) of a lattice point in one octave.
std::size_t grad_index(std::int64_t ix, std::int64_t iy, std::uint64_t seed) noexcept {
    const std::uint64_t h = mix(static_cast<std::uint64_t>(ix) * 0x8da6b343ULL ^
                                mix(static_cast<std::uint64_t>(iy) ^ seed));
    return static_cast<std::size_t>(h >> 61U);
}

constexpr double fade(double t) noexcept {
    return t * t * t * (t * (t * 6.0 - 15.0) + 10.0);
}

// 2D gradient noise (C2 between lattice cells), scaled to about -1..1.
// `grad(ix, iy)` gives a lattice point's gradient index: hashed on the spot
// for single points, looked up in a table for grids (same values, so the
// same result bit for bit).
template <typename Grad>
double gradient_noise(double x, double y, Grad&& grad) noexcept {
    const double fx = std::floor(x);
    const double fy = std::floor(y);
    const auto ix = static_cast<std::int64_t>(fx);
    const auto iy = static_cast<std::int64_t>(fy);
    const double tx = x - fx;
    const double ty = y - fy;
    const auto corner = [&](std::int64_t cx, std::int64_t cy, double dx, double dy) {
        const std::size_t g = grad(cx, cy);
        return kGradX[g] * dx + kGradY[g] * dy;
    };
    const double n00 = corner(ix, iy, tx, ty);
    const double n10 = corner(ix + 1, iy, tx - 1.0, ty);
    const double n01 = corner(ix, iy + 1, tx, ty - 1.0);
    const double n11 = corner(ix + 1, iy + 1, tx - 1.0, ty - 1.0);
    const double u = fade(tx);
    const double v = fade(ty);
    const double a = n00 + u * (n10 - n00);
    const double b = n01 + u * (n11 - n01);
    return std::clamp((a + v * (b - a)) * 1.41421356237309504880, -1.0, 1.0);
}

std::uint64_t octave_seed(int i) noexcept {
    return mix(std::uint64_t{0x5eed0000U} + static_cast<std::uint64_t>(i));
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

double Surface::post_mask(double west, double east, double north, double south, double f00,
                          double f01, double f10, double f11) const noexcept {
    const double gx = (east - west) / (2.0 * post_dx_m_);
    const double gy = (south - north) / (2.0 * post_dy_m_);
    const double slope = smoothstep(tan_start_, tan_full_, std::sqrt(gx * gx + gy * gy));
    return slope * (0.25 * (f00 + f01 + f10 + f11));
}

double Surface::mask_from(const MaskInput& in) const noexcept {
    double m[2][2];
    for (int j = 1; j <= 2; ++j) {
        for (int i = 1; i <= 2; ++i) {
            m[j - 1][i - 1] = post_mask(in.posts[j][i - 1], in.posts[j][i + 1], in.posts[j - 1][i],
                                        in.posts[j + 1][i], in.factor[j - 1][i - 1],
                                        in.factor[j - 1][i], in.factor[j][i - 1], in.factor[j][i]);
        }
    }
    const double a = m[0][0] + in.u * (m[0][1] - m[0][0]);
    const double b = m[1][0] + in.u * (m[1][1] - m[1][0]);
    return a + in.v * (b - a);
}

double Surface::mask(double lat_deg, double lon_deg) const {
    BaseSurface::Located at;
    if (!base_.locate(mask_level_, lat_deg, lon_deg, at)) {
        return 0.0;
    }
    return mask_at(at);
}

double Surface::mask_at(BaseSurface::Located& at) const {
    MaskInput in{};
    if (base_.fill_block(at)) {
        // Inside one tile (most points): the same posts and cells, read
        // directly.
        const BaseSurface::PostBlock& b = at.block;
        std::memcpy(in.posts, b.posts, sizeof in.posts);
        for (int j = 0; j < 3; ++j) {
            for (int i = 0; i < 3; ++i) {
                in.factor[j][i] = params_.material[static_cast<std::size_t>(
                    b.tile->material_at(b.row - 1 + j, b.col - 1 + i))];
            }
        }
    } else {
        const TileRect& rect = *at.rect;
        for (int j = 0; j < 4; ++j) {
            for (int i = 0; i < 4; ++i) {
                in.posts[j][i] = base_.post(rect, at.gx - 1 + i, at.gy - 1 + j);
            }
        }
        for (int j = 0; j < 3; ++j) {
            for (int i = 0; i < 3; ++i) {
                in.factor[j][i] = params_.material[static_cast<std::size_t>(
                    base_.material(rect, at.gx - 1 + i, at.gy - 1 + j))];
            }
        }
    }
    in.u = at.u;
    in.v = at.v;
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
        const std::uint64_t seed = octave_seed(i);
        const double n = gradient_noise(
            x / lambda, y / lambda,
            [seed](std::int64_t cx, std::int64_t cy) { return grad_index(cx, cy, seed); });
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
    BaseSurface::Located at;
    std::optional<double> h = base_.height(lat_deg, lon_deg, max_level, at);
    if (h) {
        // detail(), reusing the base surface's posts when they come from the
        // mask level (most of a theatre).
        const double m = at.z == mask_level_ ? mask_at(at) : mask(lat_deg, lon_deg);
        const double d =
            m > 0.0 ? params_.amplitude_m * m * noise(lat_deg, lon_deg, min_wavelength_m) : 0.0;
        *h += d;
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
    if (!any_octave && mask_out.empty()) {
        return;
    }
    std::vector<double> own_mask;
    if (mask_out.empty()) {
        own_mask.resize(nx * ny);
        mask_out = own_mask;
    }
    grid_mask(lats, lons, mask_out);
    if (any_octave) {
        add_noise(lats, lons, min_wavelength_m, mask_out, out);
    }
}

void Surface::add_noise(std::span<const double> lats, std::span<const double> lons,
                        double min_wavelength_m, std::span<const double> mask,
                        std::span<double> out) const {
    const std::size_t nx = lons.size();
    const std::size_t ny = lats.size();
    std::vector<double> xs(nx);
    std::vector<double> ys(ny);
    for (std::size_t i = 0; i < nx; ++i) {
        xs[i] = lons[i] * m_per_deg_lon_;
    }
    for (std::size_t j = 0; j < ny; ++j) {
        ys[j] = lats[j] * m_per_deg_lat_;
    }
    const auto [x_lo, x_hi] = std::minmax_element(xs.begin(), xs.end());
    const auto [y_lo, y_hi] = std::minmax_element(ys.begin(), ys.end());
    // Per octave, the gradient index of every lattice point the grid
    // touches, hashed once instead of four times per point and octave. A
    // grid much wider than its lattice tables would be worth (sparse,
    // coarse grids) hashes on the spot instead.
    struct Lattice {
        double lambda;
        std::uint64_t seed;
        std::int64_t ix0, iy0;
        std::size_t w;
        std::vector<std::uint8_t> g;  // empty: hash on the spot
    };
    std::vector<Lattice> lat;
    for (int i = 0; i < params_.octaves; ++i) {
        const double lambda = params_.longest_m / static_cast<double>(1 << i);
        if (lambda < min_wavelength_m) {
            break;
        }
        Lattice l{lambda, octave_seed(i), 0, 0, 0, {}};
        const double fx0 = std::floor(*x_lo / lambda);
        const double fx1 = std::floor(*x_hi / lambda) + 1.0;
        const double fy0 = std::floor(*y_lo / lambda);
        const double fy1 = std::floor(*y_hi / lambda) + 1.0;
        const double cells = (fx1 - fx0 + 1.0) * (fy1 - fy0 + 1.0);
        if (cells <= 4.0 * static_cast<double>(nx * ny) + 4096.0) {
            l.ix0 = static_cast<std::int64_t>(fx0);
            l.iy0 = static_cast<std::int64_t>(fy0);
            l.w = static_cast<std::size_t>(fx1 - fx0) + 1;
            const auto h = static_cast<std::size_t>(fy1 - fy0) + 1;
            l.g.resize(l.w * h);
            for (std::size_t r = 0; r < h; ++r) {
                for (std::size_t c = 0; c < l.w; ++c) {
                    l.g[r * l.w + c] = static_cast<std::uint8_t>(
                        grad_index(l.ix0 + static_cast<std::int64_t>(c),
                                   l.iy0 + static_cast<std::int64_t>(r), l.seed));
                }
            }
        }
        lat.push_back(std::move(l));
    }
    for (std::size_t j = 0; j < ny; ++j) {
        for (std::size_t i = 0; i < nx; ++i) {
            const std::size_t k = j * nx + i;
            const double m = mask[k];
            if (!(m > 0.0) || std::isnan(out[k])) {
                continue;
            }
            // The same sums in the same order as noise().
            double sum = 0.0;
            for (std::size_t o = 0; o < lat.size(); ++o) {
                const Lattice& l = lat[o];
                const auto grad = [&l](std::int64_t cx, std::int64_t cy) -> std::size_t {
                    if (l.g.empty()) {
                        return grad_index(cx, cy, l.seed);
                    }
                    return l.g[static_cast<std::size_t>(cy - l.iy0) * l.w +
                               static_cast<std::size_t>(cx - l.ix0)];
                };
                const double n = gradient_noise(xs[i] / l.lambda, ys[j] / l.lambda, grad);
                const double v = static_cast<int>(o) < params_.ridged_octaves
                                     ? 1.0 - 2.0 * std::abs(n) - kRidgedMean
                                     : n;
                sum += l.lambda * v;
            }
            out[k] += params_.amplitude_m * m * std::clamp(sum / octave_sum_, -1.0, 1.0);
        }
    }
}

void Surface::grid_mask(std::span<const double> lats, std::span<const double> lons,
                        std::span<double> mask_out) const {
    const std::size_t nx = lons.size();
    const std::size_t ny = lats.size();
    const auto per_point = [&] {
        for (std::size_t j = 0; j < ny; ++j) {
            for (std::size_t i = 0; i < nx; ++i) {
                mask_out[j * nx + i] = mask(lats[j], lons[i]);
            }
        }
    };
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
    if (static_cast<double>(w) * static_cast<double>(h) >
        4.0 * static_cast<double>(nx * ny) + 4096.0) {
        per_point();  // a sparse grid over many posts: cheaper point by point
        return;
    }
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
    // The mask at every inner post once (what mask_from() computes for the
    // four posts around a point), then bilinear per point, bit for bit as
    // mask_from().
    std::vector<double> pm(w * h, 0.0);
    for (std::size_t j = 1; j + 1 < h; ++j) {
        for (std::size_t i = 1; i + 1 < w; ++i) {
            pm[j * w + i] =
                post_mask(posts[j * w + i - 1], posts[j * w + i + 1], posts[(j - 1) * w + i],
                          posts[(j + 1) * w + i], factor[(j - 1) * w + i - 1],
                          factor[(j - 1) * w + i], factor[j * w + i - 1], factor[j * w + i]);
        }
    }
    for (std::size_t j = 0; j < ny; ++j) {
        const double fy = (90.0 - lats[j]) / span * kCells;
        const double py = std::floor(fy);
        const auto by = static_cast<std::size_t>(static_cast<std::int64_t>(py) - 1 - gy0);
        const double v = fy - py;
        for (std::size_t i = 0; i < nx; ++i) {
            const double fx = (lons[i] + 180.0) / span * kCells;
            const double px = std::floor(fx);
            const auto bx = static_cast<std::size_t>(static_cast<std::int64_t>(px) - 1 - gx0);
            const double u = fx - px;
            const double m00 = pm[(by + 1) * w + bx + 1];
            const double m01 = pm[(by + 1) * w + bx + 2];
            const double m10 = pm[(by + 2) * w + bx + 1];
            const double m11 = pm[(by + 2) * w + bx + 2];
            const double a = m00 + u * (m01 - m00);
            const double b = m10 + u * (m11 - m10);
            mask_out[j * nx + i] = a + v * (b - a);
        }
    }
}

}  // namespace viper::terrain
