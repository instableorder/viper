#include <viper/render/fires.hpp>
#include <viper/render/math.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <fire_shape.h>

namespace viper::render::fires {

namespace {

constexpr int kCoarse = 64;  // voxels along each side of what the billows are put together from

// Where a voxel, or a cell of a grid, lies in a list of them, x first. One beyond an end is the one
// at the other end. `size` along each side: a power of two.
std::size_t place_in(int size, int x, int y, int z) {
    const auto wrapped = [size](int v) { return static_cast<std::size_t>(v & (size - 1)); };
    const auto s = static_cast<std::size_t>(size);
    return (wrapped(z) * s + wrapped(y)) * s + wrapped(x);
}

// Three numbers of 0..1 for a cell of a grid (splitmix64).
float3 random3(int x, int y, int z, std::uint64_t seed) {
    std::uint64_t h = seed + (static_cast<std::uint64_t>(x) << 40U) +
                      (static_cast<std::uint64_t>(y) << 20U) + static_cast<std::uint64_t>(z);
    const auto next = [&h] {
        h += 0x9E3779B97F4A7C15U;
        std::uint64_t v = h;
        v = (v ^ (v >> 30U)) * 0xBF58476D1CE4E5B9U;
        v = (v ^ (v >> 27U)) * 0x94D049BB133111EBU;
        v ^= v >> 31U;
        return static_cast<float>(v >> 40U) / static_cast<float>(1U << 24U);
    };
    const float a = next();
    const float b = next();
    return {a, b, next()};
}

// A grid of random vectors over the tile, `cells` along each side, that repeats.
class Grid {
public:
    Grid(int cells, std::uint64_t seed) : cells_(cells) {
        for (int z = 0; z < cells; ++z) {
            for (int y = 0; y < cells; ++y) {
                for (int x = 0; x < cells; ++x) {
                    values_.push_back(random3(x, y, z, seed));
                }
            }
        }
    }
    [[nodiscard]] int cells() const noexcept { return cells_; }
    [[nodiscard]] const float3& at(int x, int y, int z) const {
        return values_[place_in(cells_, x, y, z)];
    }

private:
    int cells_;
    std::vector<float3> values_;
};

struct Cell {
    std::array<int, 3> at;
    float3 part;  // 0..1 in it
};
Cell cell_of(const Grid& grid, int x, int y, int z) {
    const auto place = [&grid](int voxel) {
        return (static_cast<float>(voxel) + 0.5F) * static_cast<float>(grid.cells()) /
               static_cast<float>(kCoarse);
    };
    const float3 p{place(x), place(y), place(z)};
    const float3 low{std::floor(p.x), std::floor(p.y), std::floor(p.z)};
    return {{static_cast<int>(low.x), static_cast<int>(low.y), static_cast<int>(low.z)}, p - low};
}

// Half balls around a random point of each cell: 1 in the middle of one, 0 in the clefts.
float heads(const Grid& points, int x, int y, int z) {
    const Cell c = cell_of(points, x, y, z);
    float nearest = 4.0F;
    for (int k = -1; k <= 1; ++k) {
        for (int j = -1; j <= 1; ++j) {
            for (int i = -1; i <= 1; ++i) {
                const float3 cell{static_cast<float>(i), static_cast<float>(j),
                                  static_cast<float>(k)};
                const float3 off = cell + points.at(c.at[0] + i, c.at[1] + j, c.at[2] + k) - c.part;
                nearest = std::min(nearest, dot(off, off));
            }
        }
    }
    return std::sqrt(std::max(1.0F - nearest, 0.0F));
}

// Random vectors at the corners of the cells, blended smoothly.
float3 smooth(const Grid& corners, int x, int y, int z) {
    const Cell c = cell_of(corners, x, y, z);
    const auto ease = [](float t) { return t * t * t * (t * (t * 6.0F - 15.0F) + 10.0F); };
    const float3 t{ease(c.part.x), ease(c.part.y), ease(c.part.z)};
    float3 sum{};
    for (int corner = 0; corner < 8; ++corner) {
        const int i = corner & 1;
        const int j = (corner >> 1) & 1;
        const int k = corner >> 2;
        const float weight =
            (i != 0 ? t.x : 1.0F - t.x) * (j != 0 ? t.y : 1.0F - t.y) * (k != 0 ? t.z : 1.0F - t.z);
        sum = sum + weight * corners.at(c.at[0] + i, c.at[1] + j, c.at[2] + k);
    }
    return sum;
}

// 0.5 on average, and all but the rarest values within 0..1.
void even_out(std::vector<float>& voxels) {
    double sum = 0.0;
    double squares = 0.0;
    for (const float v : voxels) {
        sum += static_cast<double>(v);
        squares += static_cast<double>(v) * static_cast<double>(v);
    }
    const auto n = static_cast<double>(voxels.size());
    const double mean = sum / n;
    const double scale = 0.5 / (2.2 * std::sqrt(squares / n - mean * mean));
    for (float& v : voxels) {
        v = std::clamp(static_cast<float>(0.5 + scale * (static_cast<double>(v) - mean)), 0.0F,
                       1.0F);
    }
}

// Each voxel the mean of eight.
std::vector<float> halved(const std::vector<float>& fine, int size) {
    const int half = size / 2;
    std::vector<float> coarse;
    coarse.reserve(fine.size() / 8);
    for (int z = 0; z < half; ++z) {
        for (int y = 0; y < half; ++y) {
            for (int x = 0; x < half; ++x) {
                float sum = 0.0F;
                for (int corner = 0; corner < 8; ++corner) {
                    const int i = 2 * x + (corner & 1);
                    const int j = 2 * y + ((corner >> 1) & 1);
                    const int k = 2 * z + (corner >> 2);
                    sum += fine[place_in(size, i, j, k)];
                }
                coarse.push_back(sum / 8.0F);
            }
        }
    }
    return coarse;
}

// Heads of one size (x) and eddies (yzw), on a tile that repeats.
class Billows {
public:
    Billows() {
        const Grid large_heads{4, 1};
        const Grid small_heads{8, 2};
        const Grid eddies{4, 3};
        voxels_.reserve(static_cast<std::size_t>(kCoarse) * kCoarse * kCoarse);
        for (int z = 0; z < kCoarse; ++z) {
            for (int y = 0; y < kCoarse; ++y) {
                for (int x = 0; x < kCoarse; ++x) {
                    const float3 bent = smooth(eddies, x, y, z);
                    voxels_.push_back(
                        {0.68F * heads(large_heads, x, y, z) + 0.32F * heads(small_heads, x, y, z),
                         bent.x - 0.5F, bent.y - 0.5F, bent.z - 0.5F});
                }
            }
        }
    }
    // Between the voxels, `at` in tiles.
    [[nodiscard]] float4 at(float3 at) const {
        const auto split = [](float v, int& cell) {
            const float voxel = v * static_cast<float>(kCoarse) - 0.5F;
            const float low = std::floor(voxel);
            cell = static_cast<int>(low);
            return voxel - low;
        };
        std::array<int, 3> c{};
        const float3 t{split(at.x, c[0]), split(at.y, c[1]), split(at.z, c[2])};
        float4 sum{};
        for (int corner = 0; corner < 8; ++corner) {
            const int i = corner & 1;
            const int j = (corner >> 1) & 1;
            const int k = corner >> 2;
            const float w = (i != 0 ? t.x : 1.0F - t.x) * (j != 0 ? t.y : 1.0F - t.y) *
                            (k != 0 ? t.z : 1.0F - t.z);
            const float4& v = voxels_[place_in(kCoarse, c[0] + i, c[1] + j, c[2] + k)];
            sum = {sum.x + w * v.x, sum.y + w * v.y, sum.z + w * v.z, sum.w + w * v.w};
        }
        return sum;
    }

private:
    std::vector<float4> voxels_;
};

}  // namespace

std::vector<std::uint8_t> bake_noise() {
    const Billows billows;
    int size = static_cast<int>(kNoiseSize);
    std::vector<float> voxels;
    voxels.reserve(static_cast<std::size_t>(size) * kNoiseSize * kNoiseSize);
    const auto place = [size](int voxel) {
        return (static_cast<float>(voxel) + 0.5F) / static_cast<float>(size);
    };
    const auto eddy = [](const float4& v) { return float3{v.y, v.z, v.w}; };
    for (int z = 0; z < size; ++z) {
        for (int y = 0; y < size; ++y) {
            for (int x = 0; x < size; ++x) {
                const float3 at{place(x), place(y), place(z)};
                const float4 large = billows.at(at);
                const float3 bent = at + 0.2F * eddy(large);
                const float4 small = billows.at(3.0F * bent);
                const float4 tiny = billows.at(8.0F * (bent + 0.06F * eddy(small)));
                voxels.push_back(0.58F * large.x + 0.28F * small.x + 0.14F * tiny.x);
            }
        }
    }
    even_out(voxels);
    std::vector<std::uint8_t> bytes;
    for (std::uint32_t mip = 0; mip < kNoiseMips; ++mip) {
        for (const float v : voxels) {
            bytes.push_back(static_cast<std::uint8_t>(std::lround(v * 255.0F)));
        }
        voxels = halved(voxels, size);
        size /= 2;
    }
    return bytes;
}

Rise rise(double width, double wind) noexcept {
    // The heat of a fire 20 m wide (some 400 MW), and how that of others goes with their area.
    constexpr double kBend = 1.6e-4;  // 1/m for a wind of 1 m/s
    constexpr double kCalm = 2.0e-5;  // no air is quite still
    const double wide = std::max(width, 1.0) / 20.0;
    Rise r{};
    r.bend = std::max(kBend * wind * wind / std::pow(wide, 4.0 / 3.0), kCalm);
    r.way = 3000.0 * std::sqrt(wide);
    // Newton's method from above: the way grows ever faster with the height.
    r.top = r.way;
    for (int i = 0; i < 20; ++i) {
        const double too_far = static_cast<double>(gpu::smoke_way(static_cast<float>(r.bend),
                                                                  static_cast<float>(r.top))) -
                               r.way;
        r.top -= too_far / std::hypot(1.0, 2.0 * r.bend * r.top);
    }
    return r;
}

Boxes boxes(double width, const Rise& rise) noexcept {
    const auto w = static_cast<float>(width);
    const auto bend = static_cast<float>(rise.bend);
    const auto top = static_cast<float>(rise.top);
    const float length = std::hypot(bend * top * top, top);
    Boxes s{bend * top * top / length, top / length, {}};

    // The smoke across its axis at a height of that, seen from the side: from one rim to the other.
    struct Across {
        float2 along;  // the line: least and most,
        float2 over;   // and across it
        float aside;
    };
    const auto across = [&](float height, float ground) {
        const float way = gpu::smoke_way(bend, height);
        const float radius = gpu::SMOKE_ENDS * gpu::smoke_radius(w, way);
        const float leans = 2.0F * bend * height;
        const float unit = 1.0F / std::hypot(1.0F, leans);
        const float x = bend * height * height;
        const float z = height - ground;
        // Flames stand upright over the fire.
        const bool burns = height <= gpu::FLAMES_UP * w;
        const float flames = burns ? gpu::FLAMES_OUT * w : 0.0F;
        const std::array<float2, 4> rims{{{x - radius * unit, z + radius * unit * leans},
                                          {x + radius * unit, z - radius * unit * leans},
                                          {burns ? -flames : x, z},
                                          {burns ? flames : x, z}}};
        Across a{{1.0e9F, -1.0e9F},
                 {1.0e9F, -1.0e9F},
                 std::max(radius + gpu::SMOKE_SWAYS * way, flames)};
        for (const float2& p : rims) {
            const float along = s.ahead * p.x + s.up * p.y;
            const float over = s.ahead * p.y - s.up * p.x;
            a.along = {std::min(a.along.x, along), std::max(a.along.y, along)};
            a.over = {std::min(a.over.x, over), std::max(a.over.y, over)};
        }
        return a;
    };

    // Shorter where the smoke is thin.
    constexpr std::array<float, 9> kCuts{0.0F,  0.04F, 0.10F, 0.18F, 0.28F,
                                         0.41F, 0.57F, 0.77F, 1.0F};
    for (std::size_t i = 0; i < s.boxes.size(); ++i) {
        s.boxes[i] = {{i == 0 ? 1.0e9F : kCuts[i] * length, 0.0F, 1.0e9F},
                      {i + 1 == s.boxes.size() ? -1.0e9F : kCuts[i + 1] * length, 0.0F, -1.0e9F}};
    }
    constexpr int kSteps = 96;
    // The ground may fall away beside the fire.
    Across last = across(0.0F, 0.5F * w);
    for (int step = 0; step <= kSteps; ++step) {
        const float part = static_cast<float>(step) / static_cast<float>(kSteps);
        const Across here = across(part * part * top, 0.0F);
        const float2 along{std::min(last.along.x, here.along.x),
                           std::max(last.along.y, here.along.y)};
        s.boxes.front().low.x = std::min(s.boxes.front().low.x, along.x);
        s.boxes.back().high.x = std::max(s.boxes.back().high.x, along.y);
        for (Boxes::Box& box : s.boxes) {
            if (along.y < box.low.x || along.x > box.high.x) {
                continue;
            }
            const float slack = 0.01F * here.aside;
            box.low.z = std::min({box.low.z, last.over.x - slack, here.over.x - slack});
            box.high.z = std::max({box.high.z, last.over.y + slack, here.over.y + slack});
            box.high.y = std::max(box.high.y, here.aside);
            box.low.y = -box.high.y;
        }
        last = here;
    }
    return s;
}

}  // namespace viper::render::fires
