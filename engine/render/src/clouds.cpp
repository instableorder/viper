#include <viper/render/clouds.hpp>

#include <algorithm>
#include <bit>
#include <cmath>

namespace viper::render::clouds {

namespace {

using U3 = std::array<std::uint32_t, 3>;

// Jarzynski and Olano, "Hash Functions for GPU Rendering" (2020), pcg3d.
U3 pcg3d(U3 v) noexcept {
    v[0] = v[0] * 1664525U + 1013904223U;
    v[1] = v[1] * 1664525U + 1013904223U;
    v[2] = v[2] * 1664525U + 1013904223U;
    v[0] += v[1] * v[2];
    v[1] += v[2] * v[0];
    v[2] += v[0] * v[1];
    v[0] ^= v[0] >> 16U;
    v[1] ^= v[1] >> 16U;
    v[2] ^= v[2] >> 16U;
    v[0] += v[1] * v[2];
    v[1] += v[2] * v[0];
    v[2] += v[0] * v[1];
    return v;
}

// 24 bits to a float in [0, 1): exact.
float unit(std::uint32_t h) noexcept {
    return static_cast<float>(h >> 8U) * (1.0F / 16777216.0F);
}

// Lattice point (wrapped to the tile's period) to three hashes, seeded.
U3 lattice(std::int32_t x, std::int32_t y, std::int32_t z, std::int32_t period,
           std::uint32_t seed) noexcept {
    const auto wrap = [period](std::int32_t v) {
        return static_cast<std::uint32_t>(((v % period) + period) % period);
    };
    return pcg3d({wrap(x) + seed, wrap(y) ^ (seed * 2654435761U), wrap(z)});
}

struct F3 {
    float x, y, z;
};

constexpr std::array<F3, 12> kGradients{{{1, 1, 0},
                                         {-1, 1, 0},
                                         {1, -1, 0},
                                         {-1, -1, 0},
                                         {1, 0, 1},
                                         {-1, 0, 1},
                                         {1, 0, -1},
                                         {-1, 0, -1},
                                         {0, 1, 1},
                                         {0, -1, 1},
                                         {0, 1, -1},
                                         {0, -1, -1}}};

float fade(float t) noexcept {
    return t * t * t * (t * (t * 6.0F - 15.0F) + 10.0F);
}

// Improved Perlin noise (Perlin 2002) on a lattice that repeats every `period`
// cells; about -0.9 .. 0.9.
float perlin(F3 p, std::int32_t period, std::uint32_t seed) noexcept {
    const auto fx = std::floor(p.x);
    const auto fy = std::floor(p.y);
    const auto fz = std::floor(p.z);
    const auto ix = static_cast<std::int32_t>(fx);
    const auto iy = static_cast<std::int32_t>(fy);
    const auto iz = static_cast<std::int32_t>(fz);
    const F3 f{p.x - fx, p.y - fy, p.z - fz};
    const F3 w{fade(f.x), fade(f.y), fade(f.z)};
    float corner[2][2][2];
    for (std::int32_t dz = 0; dz < 2; ++dz) {
        for (std::int32_t dy = 0; dy < 2; ++dy) {
            for (std::int32_t dx = 0; dx < 2; ++dx) {
                const U3 h = lattice(ix + dx, iy + dy, iz + dz, period, seed);
                const F3 g = kGradients[h[0] % kGradients.size()];
                corner[dz][dy][dx] = g.x * (f.x - static_cast<float>(dx)) +
                                     g.y * (f.y - static_cast<float>(dy)) +
                                     g.z * (f.z - static_cast<float>(dz));
            }
        }
    }
    const auto lerp = [](float a, float b, float t) { return a + (b - a) * t; };
    const float x00 = lerp(corner[0][0][0], corner[0][0][1], w.x);
    const float x10 = lerp(corner[0][1][0], corner[0][1][1], w.x);
    const float x01 = lerp(corner[1][0][0], corner[1][0][1], w.x);
    const float x11 = lerp(corner[1][1][0], corner[1][1][1], w.x);
    return lerp(lerp(x00, x10, w.y), lerp(x01, x11, w.y), w.z);
}

// Worley's distance to the nearest feature point (one per cell), inverted: 1 at
// a point, 0 a cell or more away. `cells` per tile; the grid wraps.
float worley(F3 u, std::int32_t cells, std::uint32_t seed) noexcept {
    const auto n = static_cast<float>(cells);
    const F3 p{u.x * n, u.y * n, u.z * n};
    const auto cx = static_cast<std::int32_t>(std::floor(p.x));
    const auto cy = static_cast<std::int32_t>(std::floor(p.y));
    const auto cz = static_cast<std::int32_t>(std::floor(p.z));
    float best = 4.0F;
    for (std::int32_t dz = -1; dz <= 1; ++dz) {
        for (std::int32_t dy = -1; dy <= 1; ++dy) {
            for (std::int32_t dx = -1; dx <= 1; ++dx) {
                const std::int32_t x = cx + dx;
                const std::int32_t y = cy + dy;
                const std::int32_t z = cz + dz;
                const U3 h = lattice(x, y, z, cells, seed ^ 0x9e3779b9U);
                const float ox = static_cast<float>(x) + unit(h[0]) - p.x;
                const float oy = static_cast<float>(y) + unit(h[1]) - p.y;
                const float oz = static_cast<float>(z) + unit(h[2]) - p.z;
                best = std::min(best, ox * ox + oy * oy + oz * oz);
            }
        }
    }
    return 1.0F - std::min(std::sqrt(best), 1.0F);
}

std::uint8_t quantise(float v) noexcept {
    return static_cast<std::uint8_t>(std::lround(std::clamp(v, 0.0F, 1.0F) * 255.0F));
}

}  // namespace

std::uint32_t hash_cell(std::int32_t x, std::int32_t y, std::int32_t z) noexcept {
    return pcg3d({static_cast<std::uint32_t>(x), static_cast<std::uint32_t>(y),
                  static_cast<std::uint32_t>(z)})[0];
}

float dither_at(const std::array<std::int32_t, 3>& world_m, std::uint32_t shift) noexcept {
    return unit(hash_cell(world_m[0] >> shift, world_m[1] >> shift, world_m[2] >> shift));
}

std::uint32_t dither_shift(double distance_m, double pixel_angle) noexcept {
    const double width = std::clamp(distance_m * pixel_angle, 1.0, 256.0);
    return static_cast<std::uint32_t>(std::bit_width(static_cast<std::uint32_t>(width)) - 1);
}

EyeCell eye_cell(const sim::Vec3& eye_ecef) noexcept {
    EyeCell c;
    const double e[3] = {eye_ecef.x, eye_ecef.y, eye_ecef.z};
    for (std::size_t i = 0; i < 3; ++i) {
        const double whole = std::floor(e[i]);
        c.metre[i] = static_cast<std::int32_t>(whole);
        c.remainder[i] = static_cast<float>(e[i] - whole);
    }
    return c;
}

float dither_for_sample(const EyeCell& eye, const std::array<float, 3>& rel,
                        std::uint32_t shift) noexcept {
    std::array<std::int32_t, 3> world{};
    for (std::size_t i = 0; i < 3; ++i) {
        world[i] = eye.metre[i] + static_cast<std::int32_t>(std::floor(eye.remainder[i] + rel[i]));
    }
    return dither_at(world, shift);
}

std::array<float, 3> noise_origin(const EyeCell& eye) noexcept {
    constexpr auto kWrapM = static_cast<std::int32_t>(8.0 * kNoiseTileM);
    std::array<float, 3> origin{};
    for (std::size_t i = 0; i < 3; ++i) {
        const std::int32_t m = ((eye.metre[i] % kWrapM) + kWrapM) % kWrapM;
        origin[i] = (static_cast<float>(m) + eye.remainder[i]) / static_cast<float>(kNoiseTileM);
    }
    return origin;
}

std::vector<std::uint8_t> bake_noise(std::uint32_t size, std::uint32_t seed) {
    std::vector<std::uint8_t> out(static_cast<std::size_t>(size) * size * size * 4);
    const auto fbm_perlin = [&](F3 u) {
        float sum = 0.0F;
        float weight = 1.0F;
        float total = 0.0F;
        for (std::int32_t period = 4; period <= 16; period *= 2) {
            const auto n = static_cast<float>(period);
            sum += weight * perlin({u.x * n, u.y * n, u.z * n}, period, seed);
            total += weight;
            weight *= 0.5F;
        }
        return std::clamp(0.5F + 0.5F * sum / total * 1.25F, 0.0F, 1.0F);
    };
    const auto fbm_worley = [&](F3 u, std::int32_t first, std::int32_t octaves) {
        float sum = 0.0F;
        float weight = 0.625F;
        float total = 0.0F;
        std::int32_t cells = first;
        for (std::int32_t o = 0; o < octaves; ++o) {
            sum += weight * worley(u, cells, seed + static_cast<std::uint32_t>(o));
            total += weight;
            weight *= 0.4F;
            cells *= 2;
        }
        return sum / total;
    };
    std::size_t at = 0;
    const float inv = 1.0F / static_cast<float>(size);
    for (std::uint32_t z = 0; z < size; ++z) {
        for (std::uint32_t y = 0; y < size; ++y) {
            for (std::uint32_t x = 0; x < size; ++x) {
                const F3 u{(static_cast<float>(x) + 0.5F) * inv,
                           (static_cast<float>(y) + 0.5F) * inv,
                           (static_cast<float>(z) + 0.5F) * inv};
                const float lumps = fbm_worley(u, 4, 3);
                const float body = fbm_perlin(u);
                out[at++] =
                    quantise(lumps + body * (1.0F - lumps));  // remap(perlin, 0, 1, worley, 1)
                out[at++] = quantise(lumps);
                out[at++] = quantise(fbm_worley(u, 8, 3));
                out[at++] = quantise(fbm_worley(u, 16, 2));
            }
        }
    }
    return out;
}

std::string_view quality_name(Quality q) noexcept {
    return q == Quality::Target ? "target" : "crude";
}

std::optional<Quality> parse_quality(std::string_view name) noexcept {
    for (const Quality q : {Quality::Crude, Quality::Target}) {
        if (name == quality_name(q)) {
            return q;
        }
    }
    return std::nullopt;
}

std::string_view offset_name(StepOffset o) noexcept {
    switch (o) {
        case StepOffset::World: return "world";
        case StepOffset::Fixed: return "fixed";
        case StepOffset::Off: return "off";
    }
    return "world";
}

std::optional<StepOffset> parse_offset(std::string_view name) noexcept {
    for (const StepOffset o : {StepOffset::World, StepOffset::Fixed, StepOffset::Off}) {
        if (name == offset_name(o)) {
            return o;
        }
    }
    return std::nullopt;
}

double cover_offset(Quality quality, double coverage) noexcept {
    constexpr double kClear = -1.0;  // the densest noise under the densest weather stays empty
    constexpr double kClosed = 1.0;
    if (coverage <= 0.0) {
        return kClear;
    }
    if (coverage >= 1.0) {
        return kClosed;
    }
    // Fitted to the baked noise: the offsets at which columns close are spread like a logistic
    // distribution. The target quality's erosion takes the same bite everywhere.
    const double eroded = quality == Quality::Target ? 0.078 : 0.0;
    const double offset = 0.009 + 0.123 * std::log(coverage / (1.0 - coverage)) + eroded;
    return std::clamp(offset, kClear, kClosed);
}

Extent2 march_extent(Extent2 target, double scale) noexcept {
    const double s = std::clamp(scale, 0.05, 1.0);
    const auto scaled = [s](std::uint32_t v) {
        return std::max<std::uint32_t>(1U, static_cast<std::uint32_t>(std::lround(v * s)));
    };
    return {scaled(target.width), scaled(target.height)};
}

Extent2 march_extent_by_angle(Extent2 target, std::span<const Fov> eyes, double scale) noexcept {
    double of_target = 0.0;
    for (const Fov& f : eyes) {
        of_target = std::max(
            {of_target, (f.left + f.right) / target.width, (f.up + f.down) / target.height});
    }
    of_target *= scale / kReferencePixelTan;
    return march_extent(target, std::clamp(of_target, 0.25, 1.0));
}

}  // namespace viper::render::clouds
