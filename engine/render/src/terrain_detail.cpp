#include "terrain_detail.hpp"

#include <algorithm>
#include <cmath>

namespace viper::render::detail {

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kMetresPerDegree = 111320.0;
// Fixed east-west scale for the detail's metric frame (mid Nevada): the
// pattern only has to be continuous, not exactly isotropic.
const double kCosRef = std::cos(36.75 * kPi / 180.0);

[[nodiscard]] std::int64_t floor_div(std::int64_t a, std::int64_t b) {
    std::int64_t q = a / b;
    if ((a % b != 0) && ((a < 0) != (b < 0))) {
        --q;
    }
    return q;
}

[[nodiscard]] double smoothstep(double e0, double e1, double x) {
    const double t = std::clamp((x - e0) / (e1 - e0), 0.0, 1.0);
    return t * t * (3.0 - 2.0 * t);
}

[[nodiscard]] std::uint32_t hash2(std::int64_t x, std::int64_t y, std::uint32_t seed) {
    auto h = static_cast<std::uint32_t>(x) * 0x8da6b343U ^
             static_cast<std::uint32_t>(y) * 0xd8163841U ^ seed * 0xcb1ab31fU;
    h ^= h >> 16;
    h *= 0x7feb352dU;
    h ^= h >> 15;
    h *= 0x846ca68bU;
    h ^= h >> 16;
    return h;
}

[[nodiscard]] double unit(std::uint32_t h) {
    return static_cast<double>(h >> 8) / 16777216.0;
}

[[nodiscard]] double catmull_rom(double p0, double p1, double p2, double p3, double t) {
    const double t2 = t * t;
    const double t3 = t2 * t;
    return 0.5 * ((2.0 * p1) + (-p0 + p2) * t + (2.0 * p0 - 5.0 * p1 + 4.0 * p2 - p3) * t2 +
                  (-p0 + 3.0 * p1 - 3.0 * p2 + p3) * t3);
}

}  // namespace

PostSampler::PostSampler(const terrain::Theatre& th, std::uint32_t level, std::uint32_t tile_x,
                         std::uint32_t tile_y)
    : level_(level),
      row0_(static_cast<std::int64_t>(tile_y) * terrain::kCells),
      col0_(static_cast<std::int64_t>(tile_x) * terrain::kCells) {
    for (int dy = -1; dy <= 1; ++dy) {
        for (int dx = -1; dx <= 1; ++dx) {
            const std::int64_t x = static_cast<std::int64_t>(tile_x) + dx;
            const std::int64_t y = static_cast<std::int64_t>(tile_y) + dy;
            const terrain::HeightTile* t = nullptr;
            if (x >= 0 && y >= 0) {
                t = th.height_tile(
                    {level, static_cast<std::uint32_t>(x), static_cast<std::uint32_t>(y)});
            }
            tiles_.at((static_cast<std::size_t>(dy + 1) * 3) + static_cast<std::size_t>(dx + 1)) =
                t;
        }
    }
}

double PostSampler::post(std::int64_t row, std::int64_t col) const {
    const std::int64_t lr = row - row0_;
    const std::int64_t lc = col - col0_;
    const std::int64_t ty = std::clamp<std::int64_t>(floor_div(lr, terrain::kCells), -1, 1);
    const std::int64_t tx = std::clamp<std::int64_t>(floor_div(lc, terrain::kCells), -1, 1);
    const terrain::HeightTile* t = tiles_[static_cast<std::size_t>((ty + 1) * 3 + tx + 1)];
    if (t != nullptr) {
        const auto r = static_cast<int>(
            std::clamp<std::int64_t>(lr - ty * terrain::kCells, 0, terrain::kCells));
        const auto c = static_cast<int>(
            std::clamp<std::int64_t>(lc - tx * terrain::kCells, 0, terrain::kCells));
        return t->height(r, c);
    }
    // Neighbour missing (theatre edge): clamp into the home tile.
    const auto r = static_cast<int>(std::clamp<std::int64_t>(lr, 0, terrain::kCells));
    const auto c = static_cast<int>(std::clamp<std::int64_t>(lc, 0, terrain::kCells));
    return tiles_[4]->height(r, c);
}

double PostSampler::height(double lat_deg, double lon_deg) const {
    const double span = terrain::span_deg(static_cast<int>(level_)) / terrain::kCells;
    const double fx = (lon_deg + 180.0) / span;
    const double fy = (90.0 - lat_deg) / span;
    const auto c = static_cast<std::int64_t>(std::floor(fx));
    const auto r = static_cast<std::int64_t>(std::floor(fy));
    const double tx = fx - static_cast<double>(c);
    const double ty = fy - static_cast<double>(r);
    std::array<double, 4> rows{};
    for (int j = 0; j < 4; ++j) {
        const std::int64_t rr = r - 1 + j;
        rows[static_cast<std::size_t>(j)] =
            catmull_rom(post(rr, c - 1), post(rr, c), post(rr, c + 1), post(rr, c + 2), tx);
    }
    return catmull_rom(rows[0], rows[1], rows[2], rows[3], ty);
}

double rock_mask(double slope) {
    return smoothstep(0.30, 0.65, slope);
}

double erosion(double lat_deg, double lon_deg, double gx, double gy, double min_wavelength_m) {
    const double mask = rock_mask(std::hypot(gx, gy));
    if (mask <= 0.0) {
        return 0.0;
    }
    const double x = lon_deg * kMetresPerDegree * kCosRef;
    const double y = lat_deg * kMetresPerDegree;
    // Ridged profile 1 - 2|sin(phase / 2)|: knife-edge crests, rounder
    // gullies. Its mean over a period is 1 - 4/pi; take that off.
    constexpr double kMean = 1.0 - 4.0 / kPi;
    double h = 0.0;
    double dx = gx;  // running slope: each octave's gullies follow the slope so far
    double dy = gy;
    double wl = 160.0;
    for (std::uint32_t o = 0; o < 10; ++o, wl *= 0.5) {  // 160 m down to 0.3 m
        const double fade = smoothstep(min_wavelength_m, 2.0 * min_wavelength_m, wl);
        if (fade <= 0.0) {
            break;
        }
        const double amp = 0.09 * wl * fade * mask;
        // Waves vary across the slope, so crests and gullies run downhill.
        const double gl = std::hypot(dx, dy);
        const double bx = gl > 1e-6 ? -dy / gl : 1.0;
        const double by = gl > 1e-6 ? dx / gl : 0.0;
        const double cx = x / wl;
        const double cy = y / wl;
        const auto ix = static_cast<std::int64_t>(std::floor(cx));
        const auto iy = static_cast<std::int64_t>(std::floor(cy));
        double acc = 0.0;
        double dacc = 0.0;
        double wsum = 0.0;
        // Every cell point within the kernel's radius (1.5 cells) lies in
        // the 4 x 4 cells picked by which half of its cell the place is in,
        // and the kernel falls to zero there: the sum has no steps where
        // the cell set changes. (A Gaussian over 3 x 3 cells dropped points
        // at a weight of 0.2 and left a height step along every cell edge:
        // thin dark lines close up.)
        const int i0 = cx - static_cast<double>(ix) < 0.5 ? -2 : -1;
        const int j0 = cy - static_cast<double>(iy) < 0.5 ? -2 : -1;
        for (int j = j0; j < j0 + 4; ++j) {
            for (int i = i0; i < i0 + 4; ++i) {
                const std::uint32_t hh = hash2(ix + i, iy + j, o);
                const double px = static_cast<double>(ix + i) + 0.2 + 0.6 * unit(hh);
                const double py =
                    static_cast<double>(iy + j) + 0.2 + 0.6 * unit(hash2(ix + i, iy + j, o + 97));
                const double ddx = cx - px;
                const double ddy = cy - py;
                const double q = 1.0 - (ddx * ddx + ddy * ddy) / 2.25;
                if (q <= 0.0) {
                    continue;
                }
                const double w = q * q * q;
                const double phase =
                    (ddx * bx + ddy * by) * 2.0 * kPi + unit(hh * 747796405U) * 2.0 * kPi;
                const double s = std::sin(phase * 0.5);
                acc += w * (1.0 - 2.0 * std::abs(s) - kMean);
                // Steer the next octaves by the slope of the smooth wave
                // under the ridge (-sin): the ridged profile's own slope
                // flips sign at each crest, which turned the finer gullies
                // abruptly there and left a height step along the crest.
                dacc += w * -0.5 * std::sin(phase);
                wsum += w;
            }
        }
        h += amp * acc / wsum;
        const double dn = dacc / wsum * 2.0 * kPi / wl;  // d(profile)/d(metre across)
        dx += amp * dn * bx;
        dy += amp * dn * by;
    }
    return h;
}

}  // namespace viper::render::detail
