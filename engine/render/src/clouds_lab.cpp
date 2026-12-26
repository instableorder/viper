#include "clouds_lab.hpp"

#include "shader_types.hpp"

#include <viper/core/log.hpp>

#include <algorithm>
#include <array>
#include <atomic>
#include <bit>
#include <cmath>
#include <fstream>
#include <iterator>
#include <random>
#include <thread>

namespace viper::render {

namespace {

// As in clouds_lab.glsl.
constexpr float kTile = 204.8F;
constexpr float kLow = -0.5F;
constexpr int kField = 2048;
constexpr int kLayers = 64;
constexpr int kLight = 1024;
constexpr int kLightLayers = 32;
constexpr int kClear = 512;
constexpr int kClearLayers = 16;
constexpr int kNoise = 96;

template <typename F>
void parallel(int n, const F& f) {
    std::atomic<int> next{0};
    std::vector<std::thread> pool;
    const unsigned threads = std::clamp(std::thread::hardware_concurrency(), 1U, 16U);
    for (unsigned t = 0; t < threads; ++t) {
        pool.emplace_back([&] {
            for (int i = next++; i < n; i = next++) {
                f(i);
            }
        });
    }
    for (std::thread& t : pool) {
        t.join();
    }
}

int wrap(int v, int n) {
    return ((v % n) + n) % n;
}

// x east, y up, z north, in Cloud Lab's units.
struct Lobe {
    float x, y, z, rx, ry, rz, k;
};

// Where the clouds are: wide flat patches with cumulus growing out of them, single cumulus of every
// size between them, and shreds.
class Layout {
public:
    std::vector<Lobe> lobes;

    // Seen from far above, clouds are one ragged pattern on every scale: where the air is good for
    // them small heads stand side by side in wide masses with bays and holes, which fall apart into
    // crumbs at their edges, in some regions drawn out along the wind. Around that small ones stand
    // in chains and streets, and over many kilometres there is nothing.
    Layout() {
        for (std::array<float, 2>& c : cells_) {
            c = {at(), at()};
        }
        for (float& v : lattice_) {
            v = rnd();
        }
        cover(0.27F);
        constexpr float kApart = 0.8F;
        constexpr int kPlaces = static_cast<int>(kTile / kApart);
        for (int j = 0; j < kPlaces; ++j) {
            for (int i = 0; i < kPlaces; ++i) {
                const float x = (static_cast<float>(i) + rnd()) * kApart;
                const float z = (static_cast<float>(j) + rnd()) * kApart;
                const float good = mass(x, z);
                if (good > 0.0F) {
                    cell(x, z, good);
                }
            }
        }
        // Where it is best some grow on.
        for (int i = 0; i < 85; ++i) {
            const auto [x, z] = find([&](float u, float v) { return 7.0F * mass(u, v); });
            cumulus(x, z, 0.35F + 0.65F * std::pow(rnd(), 1.8F));
        }
        for (int i = 0; i < 260; ++i) {
            const auto [x, z] = find([&](float u, float v) { return chain(u, v); });
            if (rnd() < 0.25F) {
                cumulus(x, z, 0.4F + 0.5F * std::pow(rnd(), 2.0F));
            } else {
                small(x, z);
            }
        }
        for (int i = 0; i < 330; ++i) {
            const auto [x, z] = find([&](float u, float v) { return street(u, v); });
            small(x, z);
        }
    }

private:
    float rnd() { return std::uniform_real_distribution<float>{0.0F, 1.0F}(rng_); }
    float jitter(float a) { return (2.0F * rnd() - 1.0F) * a; }
    float at() { return kTile * rnd(); }

    static constexpr float kWind = 0.5F;  // rad

    // A place that `likes`, 0..1, says yes to.
    template <typename F>
    std::array<float, 2> find(const F& likes) {
        std::array<float, 2> p{at(), at()};
        for (int tries = 0; tries < 60 && rnd() > likes(p[0], p[1]); ++tries) {
            p = {at(), at()};
        }
        return p;
    }

    // Repeats over the field: `u` and `v` waves along its sides.
    static float wave(float x, float z, float u, float v, float from) {
        return std::sin(6.2831853F * (u * x + v * z) / kTile + from);
    }
    static float bent_x(float x, float z) {
        return x + 5.0F * wave(x, z, 2, 3, 0.4F) + 3.0F * wave(x, z, -5, 4, 2.1F) +
               1.5F * wave(x, z, 9, 7, 3.3F);
    }
    static float bent_z(float x, float z) {
        return z + 5.0F * wave(x, z, 3, -2, 1.9F) + 3.0F * wave(x, z, 4, 6, 0.2F) +
               1.5F * wave(x, z, -8, 9, 5.0F);
    }
    // What kind of sky there is in a region, about -1..1: closed patches high up, streets low.
    static float region(float x, float z) {
        return 0.45F * (wave(x, z, 1, 1, 0.3F) + wave(x, z, -2, 1, 1.7F) + wave(x, z, 1, -3, 4.1F));
    }

    // Smooth noise, 0..1, that repeats over the field after `n` steps, a divisor of kLattice.
    float noise(float u, float v, int n) const {
        const float fu = std::floor(u);
        const float fv = std::floor(v);
        const auto corner = [&](int du, int dv) {
            const int a = wrap(static_cast<int>(fu) + du, n) * (kLattice / n);
            const int b = wrap(static_cast<int>(fv) + dv, n) * (kLattice / n);
            return lattice_[static_cast<std::size_t>((b + n) % kLattice * kLattice + a)];
        };
        const auto ease = [](float t) { return t * t * (3.0F - 2.0F * t); };
        const float a = ease(u - fu);
        const float b = ease(v - fv);
        return std::lerp(std::lerp(corner(0, 0), corner(1, 0), a),
                         std::lerp(corner(0, 1), corner(1, 1), a), b);
    }

    // How good the air is for clouds: above 0 there are some, 0.3 is the middle of a wide mass.
    float mass(float x, float z) const {
        const float bx = bent_x(x, z);
        const float bz = bent_z(x, z);
        constexpr std::array<float, 6> kShares{0.26F, 0.42F, 0.4F, 0.34F, 0.26F, 0.2F};
        float sum = 0.0F;
        int n = 4;
        for (const float share : kShares) {
            const float per = static_cast<float>(n) / kTile;
            sum += share * (noise(bx * per, bz * per, n) - 0.5F);
            n *= 2;
        }
        // Rolls along the wind, in some regions.
        const float rolls = std::clamp(-1.8F * region(z, x), 0.0F, 1.0F);
        const float row = wave(bx, bz, -15, 27, 0.0F) + 0.6F * wave(bx, bz, -26, 47, 1.0F);
        return sum + 0.07F * rolls * row + 0.05F * region(x, z) - needed_;
    }

    // Sets how good the air has to be so that masses take this share of the sky.
    void cover(float share) {
        constexpr int kSide = 200;
        std::vector<float> all;
        for (int i = 0; i < kSide * kSide; ++i) {
            all.push_back(mass(static_cast<float>(i % kSide) * kTile / kSide,
                               static_cast<float>(i / kSide) * kTile / kSide));
        }
        const auto at = all.begin() + static_cast<std::ptrdiff_t>((1.0F - share) * kSide * kSide);
        std::nth_element(all.begin(), at, all.end());
        needed_ += *at;
    }

    // One head of a mass and what it stands on.
    void cell(float x, float z, float good) {
        const float g = std::min(good / 0.22F, 1.0F);
        const float r = 0.3F + (0.3F + 0.35F * rnd()) * g;
        const float up = 0.35F + g * (0.25F + 0.75F * rnd() * rnd());
        lobes.push_back(
            {x, 0.35F + 0.15F * rnd(), z, 1.25F * r, 0.3F + 0.35F * r, 1.05F * r, 0.12F});
        lobes.push_back(
            {x + jitter(0.35F), up, z + jitter(0.35F), 0.85F * r, 0.7F * r, 0.8F * r, 0.08F});
        if (g > 0.5F && rnd() < 0.4F) {
            const float b = r * (0.4F + 0.3F * rnd());
            lobes.push_back({x + jitter(0.6F), up + 0.35F * r, z + jitter(0.6F), b, b, b, 0.06F});
        }
    }

    // Near the borders between the open cells, though not all along them.
    float chain(float x, float z) const {
        const float bx = bent_x(x, z);
        const float bz = bent_z(x, z);
        float nearest = 1.0e6F;
        float second = 1.0e6F;
        for (const auto& [cx, cz] : cells_) {
            const float dx = std::remainder(bx - cx, kTile);
            const float dz = std::remainder(bz - cz, kTile);
            const float d = std::sqrt(dx * dx + dz * dz);
            second = std::min(second, std::max(nearest, d));
            nearest = std::min(nearest, d);
        }
        const float off = (second - nearest) / 2.6F;
        const float there = std::clamp(
            0.55F + 0.7F * wave(x, z, 4, -3, 2.2F) * wave(x, z, 3, 5, 0.9F) + 0.6F * region(x, z),
            0.0F, 1.0F);
        return std::exp(-off * off) * there;
    }

    static float street(float x, float z) {
        // Whole waves over the field, about across the wind, 9 units apart.
        const float bx = x + 0.5F * (bent_x(x, z) - x);
        const float bz = z + 0.5F * (bent_z(x, z) - z);
        const float row = 0.5F + 0.5F * wave(bx, bz, -11, 20, 0.0F);
        const float along = 0.5F + 0.5F * wave(x, z, 13, 7, 6.0F * wave(x, z, 2, 1, 0.0F));
        return std::pow(row, 7.0F) * (0.35F + 0.65F * along) *
               std::clamp(0.35F - 1.4F * region(x, z), 0.0F, 1.0F);
    }

    // A little heap, drawn out along the wind: most clouds there are.
    void small(float cx, float cz) {
        const float s = 0.2F + 0.45F * std::pow(rnd(), 2.5F);
        const float length = s * (1.6F + 2.2F * rnd());
        const float high = s * (0.9F + 1.2F * rnd());
        const float turn = kWind + 1.2F * (rnd() + rnd() - 1.0F);
        const int parts = 6 + static_cast<int>(16.0F * s);
        for (int i = 0; i < parts; ++i) {
            const float u = 2.0F * rnd() - 1.0F;
            const float v = (2.0F * rnd() - 1.0F) * s * 0.9F * std::sqrt(1.0F - u * u);
            const float r = s * (0.45F + 0.5F * rnd()) * (1.1F - 0.45F * u * u) + 0.08F;
            lobes.push_back({cx + u * length * std::cos(turn) - v * std::sin(turn),
                             0.3F + 0.4F * r + (1.0F - u * u) * high * rnd(),
                             cz + u * length * std::sin(turn) + v * std::cos(turn), 1.2F * r,
                             0.8F * r, r, 0.08F});
        }
    }

    // After cumulus() of Cloud Lab's forms.mjs, `s` times as large, and turned. There the heads are
    // always in the same places; here every cloud is built anew: most are low and drawn out, some
    // heaped up, and few grow into towers.
    void cumulus(float cx, float cz, float s) {
        const float kind = rnd();
        const float high = kind < 0.6F    ? 0.9F + 0.8F * rnd()
                           : kind < 0.92F ? 1.7F + 1.1F * rnd()
                                          : 2.8F + 1.2F * rnd();
        const float drawn = kind < 0.6F ? 0.8F + 1.0F * rnd() : 0.6F + 0.5F * rnd();
        const float broad = 0.7F + 0.6F * rnd();
        const float turn = 6.2831853F * rnd();
        const float ca = std::cos(turn);
        const float sa = std::sin(turn);
        const auto puff = [&](float x, float y, float z, float rx, float ry, float rz,
                              float k = 0.095F) {
            const float a = std::sqrt(ca * ca * rx * rx + sa * sa * rz * rz);
            const float b = std::sqrt(sa * sa * rx * rx + ca * ca * rz * rz);
            lobes.push_back({cx + s * (ca * x - sa * z), s * y, cz + s * (sa * x + ca * z), s * a,
                             s * ry, s * b, k * s});
        };
        const auto head = [&](float x, float y, float z, float r, float h, float d, int n) {
            puff(x, y, z, r, h, d);
            for (int i = 0; i < n; ++i) {
                const float a = rnd() * 6.2831853F;
                const float v = rnd() * 1.44F - 0.52F;
                const float u = std::sqrt(1.0F - v * v);
                const float size = 0.19F + rnd() * 0.34F;
                const float spread = 1.0F - size * 0.67F + rnd() * 0.23F;
                const float b = r * size;
                puff(x + r * spread * u * std::cos(a), y + h * v * spread,
                     z + d * u * std::sin(a) * spread, b, b * (0.78F + rnd() * 0.51F),
                     b * (0.84F + rnd() * 0.3F), 0.063F);
            }
        };
        const float tilt = jitter(0.17F);
        const float crown = jitter(0.42F);
        // Low horizontal shelf, then a series of updrafts of unequal age.
        puff(0.0F, 0.48F, 0.05F, 2.7F * drawn, 0.6F, 1.5F * broad);
        const int low = static_cast<int>(20.0F * drawn);
        for (int i = 0; i < low; ++i) {
            const float x = jitter(1.0F);
            const float r = 0.38F + rnd() * 0.6F;
            const float z = jitter(1.35F * broad) * std::sqrt(1.0F - 0.8F * x * x);
            puff(3.1F * drawn * x, 0.32F + rnd() * 0.28F, z, r * 1.33F, 0.36F + r * 0.25F,
                 r * 0.96F);
        }
        const float peak = jitter(0.65F);
        const float narrow = 0.35F + 0.5F * rnd();
        const int columns = 3 + static_cast<int>((3.0F + 6.0F * rnd()) * drawn);
        for (int i = 0; i < columns; ++i) {
            const float x = i == 0 ? peak : jitter(0.85F);
            const float z = jitter(0.9F * broad) * std::sqrt(1.0F - x * x);
            const float away = (x - peak) / narrow;
            const float top =
                i == 0 ? high
                       : high * (0.35F + 0.65F * std::exp(-away * away)) * (0.6F + 0.4F * rnd());
            float r = std::min(0.65F + 0.55F * rnd(), 0.3F + 0.6F * top);
            for (float y = std::min(0.8F, 0.6F * top);;) {
                const float bent = tilt * y + crown * std::max(0.0F, y - 1.0F) * 0.5F;
                head(2.7F * drawn * x + jitter(0.25F) + bent, y, z + jitter(0.25F), r,
                     r * (0.8F + 0.45F * rnd()), r * (0.85F + 0.25F * rnd()),
                     10 + static_cast<int>(8.0F * rnd()));
                if (y >= top) {
                    break;
                }
                y = std::min(y + r, top + 0.01F);
                r *= 0.8F + 0.2F * rnd();
            }
        }
        const int around = static_cast<int>(24.0F * drawn);
        for (int i = 0; i < around; ++i) {
            const float a = rnd() * 6.2831853F;
            const float b = 0.16F + 0.43F * rnd();
            puff(3.4F * drawn * std::cos(a) + jitter(0.46F), rnd() * 0.76F,
                 1.8F * broad * std::sin(a) + jitter(0.32F), b, 0.47F * b, b * 0.7F);
        }
    }

    static constexpr int kLattice = 128;
    float needed_ = 0.0F;
    std::mt19937 rng_{18};
    std::array<float, std::size_t{kLattice} * kLattice> lattice_{};
    std::array<std::array<float, 2>, 26> cells_{};  // middles of the open ones
};

// scaffold() of forms.mjs over a volume that repeats: the smooth union of all lobes. In cells twice
// as large as the field's: distances are smooth, and the noise makes everything smaller.
constexpr int kForm = kField / 2;
constexpr int kFormLayers = kLayers / 2;

std::vector<std::uint8_t> scaffold(const std::vector<Lobe>& lobes) {
    std::vector<std::uint8_t> data(std::size_t{kForm} * kForm * kFormLayers, 0);
    constexpr float kSide = kTile / static_cast<float>(kForm);
    constexpr int kBands = 128;
    constexpr int kRows = kForm / kBands;
    constexpr float kGain = 127.5F / 0.84F;
    const auto reach = [](const Lobe& l) {
        return 1.0F + std::min(0.86F, 0.49F / std::min({l.rx, l.ry, l.rz}));
    };
    const auto first = [](float at) { return static_cast<int>(std::floor(at / kSide)); };
    // Which lobes each band of rows has to look at.
    std::vector<std::vector<std::uint32_t>> of_band(kBands);
    for (std::size_t i = 0; i < lobes.size(); ++i) {
        const Lobe& l = lobes[i];
        const float far = l.rz * reach(l);
        const int last = first(l.z + far) + 1;
        const int from = static_cast<int>(
            std::floor(static_cast<float>(first(l.z - far)) / static_cast<float>(kRows)));
        for (int b = from; b * kRows <= last; ++b) {
            of_band[static_cast<std::size_t>(wrap(b, kBands))].push_back(
                static_cast<std::uint32_t>(i));
        }
    }
    parallel(kBands, [&](int band) {
        const int row0 = band * kRows;
        for (const std::uint32_t i : of_band[static_cast<std::size_t>(band)]) {
            const Lobe& l = lobes[i];
            const float r = std::min({l.rx, l.ry, l.rz});
            const float rel = reach(l);
            const float width = l.k * kGain;
            const int z0 = std::max(first(l.y - kLow - l.ry * rel), 0);
            const int z1 = std::min(first(l.y - kLow + l.ry * rel) + 1, kFormLayers - 1);
            for (int y = row0; y < row0 + kRows; ++y) {
                float off = (static_cast<float>(y) + 0.5F) * kSide - l.z;
                off -= kTile * std::round(off / kTile);
                const float dy = off / l.rz;
                for (int k = z0; k <= z1; ++k) {
                    const float dz = ((static_cast<float>(k) + 0.5F) * kSide + kLow - l.y) / l.ry;
                    const float part = dy * dy + dz * dz;
                    const float rest = rel * rel - part;
                    if (rest <= 0.0F) {
                        continue;
                    }
                    const float half = l.rx * std::sqrt(rest);
                    std::uint8_t* line =
                        &data[(static_cast<std::size_t>(k) * kForm + static_cast<std::size_t>(y)) *
                              kForm];
                    for (int x = first(l.x - half); x <= first(l.x + half) + 1; ++x) {
                        const float dx = ((static_cast<float>(x) + 0.5F) * kSide - l.x) / l.rx;
                        const float v = 127.5F + kGain * r * (1.0F - std::sqrt(part + dx * dx));
                        std::uint8_t& to = line[x & (kForm - 1)];
                        const auto b = static_cast<float>(to);
                        const float t = std::max(0.0F, width - std::abs(b - v));
                        to = static_cast<std::uint8_t>(std::clamp(
                            std::max(v, b) + 0.25F * t * t / width + 0.5F, 0.0F, 255.0F));
                    }
                }
            }
        }
    });
    return data;
}

// In cells times ten: how far every cell is from the nearest that holds cloud, both as boxes.
std::vector<std::uint8_t> clear_of(std::span<const std::uint32_t> occupied) {
    constexpr int kReach = 25;
    constexpr float kFar = 1.0e6F;
    std::vector<float> d(occupied.size());
    std::transform(occupied.begin(), occupied.end(), d.begin(),
                   [](std::uint32_t o) { return o != 0 ? 0.0F : kFar; });
    for (int axis = 0; axis < 3; ++axis) {
        const std::vector<float> from = d;
        parallel(kClearLayers, [&](int z) {
            for (int y = 0; y < kClear; ++y) {
                for (int x = 0; x < kClear; ++x) {
                    float best = kFar;
                    for (int k = -kReach; k <= kReach; ++k) {
                        const int nz = axis == 2 ? z + k : z;
                        if (nz < 0 || nz >= kClearLayers) {
                            continue;
                        }
                        const int nx = axis == 0 ? wrap(x + k, kClear) : x;
                        const int ny = axis == 1 ? wrap(y + k, kClear) : y;
                        const auto gap = static_cast<float>(std::max(std::abs(k) - 1, 0));
                        best = std::min(
                            best, from[static_cast<std::size_t>((nz * kClear + ny) * kClear + nx)] +
                                      gap * gap);
                    }
                    d[static_cast<std::size_t>((z * kClear + y) * kClear + x)] = best;
                }
            }
        });
    }
    std::vector<std::uint8_t> out(d.size());
    std::transform(d.begin(), d.end(), out.begin(), [](float s) {
        // Less what the reads between texels and the noise reach over.
        const float cells = std::min(std::sqrt(s), static_cast<float>(kReach) - 1.0F) - 0.4F;
        return static_cast<std::uint8_t>(std::clamp(10.0F * cells, 0.0F, 255.0F));
    });
    return out;
}

// The noise with all its mips.
std::vector<std::uint8_t> load_cells(std::uint32_t& mips) {
    std::ifstream file{"data/clouds-lab/cells.dat", std::ios::binary};
    std::vector<std::uint8_t> all{std::istreambuf_iterator<char>{file}, {}};
    if (all.size() != std::size_t{kNoise} * kNoise * kNoise * 4) {
        return {};
    }
    mips = 1;
    std::size_t from = 0;
    for (std::size_t n = kNoise; n % 2 == 0 && n > 3; n /= 2) {
        const std::size_t to = all.size();
        const std::size_t half = n / 2;
        all.resize(to + half * half * half * 4);
        for (std::size_t i = 0; i < half * half * half * 4; ++i) {
            const std::size_t texel = i / 4;
            const std::size_t x = texel % half * 2;
            const std::size_t y = texel / half % half * 2;
            const std::size_t z = texel / half / half * 2;
            unsigned sum = 4;
            for (std::size_t c = 0; c < 8; ++c) {
                sum += all[from + (((z + c / 4) * n + y + c / 2 % 2) * n + x + c % 2) * 4 + i % 4];
            }
            all[to + i] = static_cast<std::uint8_t>(sum / 8);
        }
        from = to;
        ++mips;
    }
    return all;
}

ImageDesc volume(VkFormat format, std::uint32_t size, std::uint32_t layers, std::uint32_t mips,
                 VkImageUsageFlags usage) {
    ImageDesc d;
    d.format = format;
    d.extent = {size, size, layers};
    d.mips = mips;
    d.type = VK_IMAGE_TYPE_3D;
    d.view_type = VK_IMAGE_VIEW_TYPE_3D;
    d.usage = VK_IMAGE_USAGE_SAMPLED_BIT | usage;
    return d;
}

// Each mip out of the one before, all of them in the layout GENERAL, after a compute shader wrote
// the first and before others read it.
void fill_mips(VkCommandBuffer cmd, const Image& image) {
    constexpr VkImageLayout kGeneral = VK_IMAGE_LAYOUT_GENERAL;
    memory_barrier(cmd, VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
                   VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT, VK_PIPELINE_STAGE_2_BLIT_BIT,
                   VK_ACCESS_2_TRANSFER_READ_BIT | VK_ACCESS_2_TRANSFER_WRITE_BIT);
    const auto side = [](std::uint32_t n, std::uint32_t mip) {
        return static_cast<std::int32_t>(std::max(n >> mip, 1U));
    };
    for (std::uint32_t mip = 1; mip < image.mips; ++mip) {
        VkImageBlit r{};
        r.srcSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, mip - 1, 0, 1};
        r.dstSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, mip, 0, 1};
        r.srcOffsets[1] = {side(image.extent.width, mip - 1), side(image.extent.height, mip - 1),
                           side(image.extent.depth, mip - 1)};
        r.dstOffsets[1] = {side(image.extent.width, mip), side(image.extent.height, mip),
                           side(image.extent.depth, mip)};
        vkCmdBlitImage(cmd, image.image, kGeneral, image.image, kGeneral, 1, &r, VK_FILTER_LINEAR);
        memory_barrier(cmd, VK_PIPELINE_STAGE_2_BLIT_BIT, VK_ACCESS_2_TRANSFER_WRITE_BIT,
                       VK_PIPELINE_STAGE_2_BLIT_BIT | VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
                       VK_ACCESS_2_TRANSFER_READ_BIT | VK_ACCESS_2_TRANSFER_WRITE_BIT |
                           VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT);
    }
}

}  // namespace

CloudsLab::CloudsLab(RenderContext& ctx, VkSampler sampler, VkSampler everywhere,
                     const Image& sun_depth)
    : ctx_(ctx), sampler_(sampler) {
    Gpu& g = ctx_.gpu();
    std::uint32_t mips = 1;
    const std::vector<std::uint8_t> noise = load_cells(mips);
    if (noise.empty()) {
        VIPER_LOG_ERROR("render", "clouds: data/clouds-lab/cells.dat is missing");
        return;
    }
    const Layout there;
    const std::vector<std::uint8_t> form = scaffold(there.lobes);
    constexpr VkImageUsageFlags kCopied = VK_IMAGE_USAGE_TRANSFER_DST_BIT;
    constexpr VkImageUsageFlags kMade = VK_IMAGE_USAGE_STORAGE_BIT |
                                        VK_IMAGE_USAGE_TRANSFER_SRC_BIT |
                                        VK_IMAGE_USAGE_TRANSFER_DST_BIT;
    field = g.create_image(volume(VK_FORMAT_R8G8_UNORM, kField, kLayers, 7, kMade), "lab field");
    lighting = g.create_image(volume(VK_FORMAT_R8G8B8A8_UNORM, kLight, kLightLayers, 6, kMade),
                              "lab light");
    occupied_ = g.create_buffer(std::size_t{kClear} * kClear * kClearLayers * 4,
                                VK_BUFFER_USAGE_STORAGE_BUFFER_BIT, true, "lab occupied");
    if (field.image == VK_NULL_HANDLE || lighting.image == VK_NULL_HANDLE ||
        occupied_.mapped == nullptr ||
        !upload_cloud_image(g, cells,
                            volume(VK_FORMAT_R8G8B8A8_UNORM, kNoise, kNoise, mips, kCopied), 4,
                            noise, "lab noise") ||
        !upload_cloud_image(g, form_, volume(VK_FORMAT_R8_UNORM, kForm, kFormLayers, 1, kCopied), 1,
                            form, "lab form")) {
        return;
    }
    constexpr VkDescriptorType kTexture = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
    constexpr VkDescriptorType kStorage = VK_DESCRIPTOR_TYPE_STORAGE_IMAGE;
    constexpr VkShaderStageFlags kCompute = VK_SHADER_STAGE_COMPUTE_BIT;
    const BindingDesc bindings[] = {
        {0, kTexture, kCompute}, {1, kTexture, kCompute},
        {2, kStorage, kCompute}, {3, kTexture, kCompute},
        {4, kStorage, kCompute}, {5, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, kCompute},
        {6, kStorage, kCompute}};
    set_layout_ = create_set_layout(g, bindings);
    layout_ = ctx_.pipeline_layout(set_layout_);
    set_ = ctx_.allocate(set_layout_);
    field_top_ = g.create_view(field, VK_IMAGE_VIEW_TYPE_3D, 0, 1);
    lighting_top_ = g.create_view(lighting, VK_IMAGE_VIEW_TYPE_3D, 0, 1);
    field_pipe_ = create_compute_pipeline(g, "clouds_lab_field.comp", layout_);
    light_pipe_ = create_compute_pipeline(g, "clouds_lab_light.comp", layout_);
    sun_pipe_ = create_compute_pipeline(g, "clouds_lab_sun.comp", layout_);
    if (set_ == VK_NULL_HANDLE || field_pipe_ == VK_NULL_HANDLE || light_pipe_ == VK_NULL_HANDLE ||
        sun_pipe_ == VK_NULL_HANDLE) {
        return;
    }
    constexpr VkImageLayout kRead = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
    constexpr VkImageLayout kGeneral = VK_IMAGE_LAYOUT_GENERAL;
    DescriptorWriter()
        .image(0, kTexture, cells.view, kRead, everywhere)
        .image(1, kTexture, form_.view, kRead, sampler_)
        .image(2, kStorage, field_top_, kGeneral)
        .image(3, kTexture, field.view, kRead, sampler_)
        .image(4, kStorage, lighting_top_, kGeneral)
        .buffer(5, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, occupied_)
        .image(6, kStorage, sun_depth.view, kGeneral)
        .write(ctx_.device(), set_);
    auto* const cloudy = static_cast<std::uint32_t*>(occupied_.mapped);
    const std::span<std::uint32_t> all{cloudy, std::size_t{kClear} * kClear * kClearLayers};
    std::fill(all.begin(), all.end(), 0U);
    g.submit_now([&](VkCommandBuffer cmd) {
        for (Image* i : {&field, &lighting}) {
            transition(cmd, *i, kGeneral, VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
                       VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT);
        }
    });
    g.submit_now([&](VkCommandBuffer cmd) {
        vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, field_pipe_);
        vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, layout_, 1, 1, &set_, 0,
                                nullptr);
        vkCmdDispatch(cmd, kField / 8, kField / 8, kLayers / 8);
        fill_mips(cmd, field);
        memory_barrier(cmd, VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
                       VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT, VK_PIPELINE_STAGE_2_HOST_BIT,
                       VK_ACCESS_2_HOST_READ_BIT);
        transition(cmd, field, kRead,
                   VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT | VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
                   VK_ACCESS_2_SHADER_SAMPLED_READ_BIT);
    });
    g.destroy_later(form_);  // only the bake reads it, and it is large
    const auto cloud =
        std::count_if(all.begin(), all.end(), [](std::uint32_t o) { return o != 0; });
    ok_ = upload_cloud_image(g, clear, volume(VK_FORMAT_R8_UNORM, kClear, kClearLayers, 1, kCopied),
                             1, clear_of(all), "lab clear");
    VIPER_LOG_INFO("render", "clouds: lab field of {} lobes, {:.1f} % of its cells hold cloud",
                   there.lobes.size(),
                   100.0 * static_cast<double>(cloud) / static_cast<double>(all.size()));
}

CloudsLab::~CloudsLab() {
    Gpu& g = ctx_.gpu();
    for (Image* i : {&cells, &field, &lighting, &clear}) {
        g.destroy_later(*i);
    }
    g.destroy_later(occupied_);
    g.destroy_later(field_top_);
    g.destroy_later(lighting_top_);
    g.destroy_later(field_pipe_);
    g.destroy_later(light_pipe_);
    g.destroy_later(sun_pipe_);
    if (layout_ != VK_NULL_HANDLE) {
        vkDestroyPipelineLayout(ctx_.device(), layout_, nullptr);
    }
    if (set_layout_ != VK_NULL_HANDLE) {
        vkDestroyDescriptorSetLayout(ctx_.device(), set_layout_, nullptr);
    }
}

void CloudsLab::add_light_pass(PrepareContext& ctx, Image& sun_depth,
                               const std::array<float, 4>& layer, int first, int parts) {
    ctx.graph.add_pass(
        "clouds light",
        {{&field, Use::SampledCompute},
         {&lighting, Use::StorageWrite},
         {&sun_depth, Use::StorageWrite}},
        [this, layer, first, parts, frame_set = ctx.frame_set](PassContext& c) {
            const VkDescriptorSet sets[] = {frame_set, set_};
            vkCmdBindDescriptorSets(c.cmd, VK_PIPELINE_BIND_POINT_COMPUTE, layout_, 0, 2, sets, 0,
                                    nullptr);
            gpu::CloudLightPush push{};
            push.layer = {layer[0], layer[1], layer[2], layer[3]};
            const auto dispatch = [&](VkPipeline pipe, int layers, int each, std::uint32_t size) {
                vkCmdBindPipeline(c.cmd, VK_PIPELINE_BIND_POINT_COMPUTE, pipe);
                const int part = layers / kLightParts;
                for (int l = first * part; l < (first + parts) * part; l += each) {
                    push.first = l;
                    vkCmdPushConstants(c.cmd, layout_, VK_SHADER_STAGE_ALL, 0, sizeof(push), &push);
                    vkCmdDispatch(c.cmd, size / 8, size / 8, 1);
                }
            };
            dispatch(light_pipe_, kLightLayers, 4, kLight);
            dispatch(sun_pipe_, VIPER_CLOUDS_SUN_LAYERS, 1, VIPER_CLOUDS_SUN_SIZE);
            if (first + parts == kLightParts) {
                fill_mips(c.cmd, lighting);
            }
        });
}

}  // namespace viper::render
