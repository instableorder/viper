#include <viper/render/clouds_field.hpp>

#include <algorithm>
#include <array>
#include <atomic>
#include <clouds_shape.h>
#include <cmath>
#include <cstddef>
#include <numbers>
#include <random>
#include <shared.h>
#include <span>
#include <thread>
#include <utility>

namespace viper::render::clouds {

namespace {

constexpr auto kPi = std::numbers::pi_v<float>;

constexpr int kShape = VIPER_CLOUDS_SHAPE_SIZE;
constexpr float kTileM = VIPER_CLOUDS_TILE_M;
constexpr float kCellM = kTileM / static_cast<float>(kShape);
constexpr float kSpanM = VIPER_CLOUDS_SHAPE_SPAN_M;

constexpr int kMap = VIPER_CLOUDS_MAP_SIZE;
constexpr float kMapM = VIPER_CLOUDS_MAP_M;
constexpr float kMapCellM = kMapM / static_cast<float>(kMap);
constexpr int kCopies = static_cast<int>(kMapM / kTileM);  // of the shape along a side of the map
constexpr int kOwners = kMap / kCopies;                    // map texels along a side of one copy
constexpr int kShapePerMap = kShape / kOwners;
static_assert(kCopies * kOwners == kMap && kShapePerMap * kOwners == kShape);

constexpr int kLane = VIPER_CLOUDS_LANE_SIZE;
constexpr float kLaneCellM = kMapM / static_cast<float>(kLane);
constexpr auto kLaneSide = static_cast<std::size_t>(kLane);
constexpr int kLaneLayers = VIPER_CLOUDS_LANE_LAYERS;
constexpr int kEighths = VIPER_CLOUDS_LANE_EIGHTHS;
constexpr int kMapPerLane = kMap / kLane;
static_assert(kMapPerLane * kLane == kMap && kMapPerLane % 2 == 0);

// Smallest distance above a map texel that counts as cloud overhead: with it the footprints add up
// to the share of the sky where the density really adds up to an optical depth over 0.1. The haze
// at the sides of the bases is thinner than that.
constexpr float kCoveredM = 52.0F;

template <typename F>
void parallel_for(int n, const F& f) {
    const unsigned threads = std::clamp(std::thread::hardware_concurrency(), 1U, 16U);
    std::atomic<int> next{0};
    std::vector<std::thread> pool;
    pool.reserve(threads);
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

constexpr int wrap(int v, int n) noexcept {
    const int r = v % n;
    return r < 0 ? r + n : r;
}

constexpr float mix(float a, float b, float t) noexcept {
    return a + (b - a) * t;
}

float smooth(float edge0, float edge1, float x) noexcept {
    const float t = std::clamp((x - edge0) / (edge1 - edge0), 0.0F, 1.0F);
    return t * t * (3.0F - 2.0F * t);
}

std::uint32_t hash3(int x, int y, int z, std::uint32_t seed) noexcept {
    std::uint32_t h = seed * 0x9E3779B1U + static_cast<std::uint32_t>(x) * 0x85EBCA77U;
    h = (h ^ (h >> 15U)) * 0xC2B2AE3DU + static_cast<std::uint32_t>(y) * 0x27D4EB2FU;
    h = (h ^ (h >> 13U)) * 0x165667B1U + static_cast<std::uint32_t>(z) * 0x9E3779B1U;
    h = (h ^ (h >> 16U)) * 0x85EBCA77U;
    return h ^ (h >> 14U);
}

float unit(std::uint32_t h) noexcept {
    return static_cast<float>(h >> 8U) * (1.0F / 16777216.0F);
}

struct F3 {
    float x, y, z;
};

// The random values of a freq^3 lattice that repeats, once: the noises read each many times.
class Lattice {
public:
    Lattice(int freq, std::uint32_t seed) : freq_(freq) {
        values_.reserve(static_cast<std::size_t>(freq) * static_cast<std::size_t>(freq) *
                        static_cast<std::size_t>(freq));
        for (int z = 0; z < freq; ++z) {
            for (int y = 0; y < freq; ++y) {
                for (int x = 0; x < freq; ++x) {
                    values_.push_back(hash3(x, y, z, seed));
                }
            }
        }
    }
    [[nodiscard]] int freq() const noexcept { return freq_; }
    [[nodiscard]] std::uint32_t at(int x, int y, int z) const noexcept {
        const int i = (wrap(z, freq_) * freq_ + wrap(y, freq_)) * freq_ + wrap(x, freq_);
        return values_[static_cast<std::size_t>(i)];
    }

private:
    int freq_;
    std::vector<std::uint32_t> values_;
};

// The largest of round domes, one per lattice cell: round outwards, creased inwards.
float domes(F3 p, const Lattice& lattice) noexcept {
    const auto freq = static_cast<float>(lattice.freq());
    p = {p.x * freq, p.y * freq, p.z * freq};
    const auto cx = static_cast<int>(std::floor(p.x));
    const auto cy = static_cast<int>(std::floor(p.y));
    const auto cz = static_cast<int>(std::floor(p.z));
    float best = 0.0F;
    for (int z = cz - 1; z <= cz + 1; ++z) {
        for (int y = cy - 1; y <= cy + 1; ++y) {
            for (int x = cx - 1; x <= cx + 1; ++x) {
                const std::uint32_t h = lattice.at(x, y, z);
                const float dx = p.x - (static_cast<float>(x) + unit(h));
                const float dy = p.y - (static_cast<float>(y) + unit(h * 0x9E3779B1U + 7U));
                const float dz = p.z - (static_cast<float>(z) + unit(h * 0xC2B2AE3DU + 13U));
                const float r = 0.72F + 0.33F * unit(h * 0x27D4EB2FU + 29U);
                best = std::max(best, 1.0F - (dx * dx + dy * dy + dz * dz) / (r * r));
            }
        }
    }
    return best;
}

float value_noise(F3 p, const Lattice& lattice) noexcept {
    const auto freq = static_cast<float>(lattice.freq());
    p = {p.x * freq, p.y * freq, p.z * freq};
    const auto ease = [](float t) { return t * t * (3.0F - 2.0F * t); };
    const float bx = std::floor(p.x);
    const float by = std::floor(p.y);
    const float bz = std::floor(p.z);
    const float fx = ease(p.x - bx);
    const float fy = ease(p.y - by);
    const float fz = ease(p.z - bz);
    const auto x = static_cast<int>(bx);
    const auto y = static_cast<int>(by);
    const auto z = static_cast<int>(bz);
    const auto row = [&](int j, int k) {
        return mix(unit(lattice.at(x, j, k)), unit(lattice.at(x + 1, j, k)), fx);
    };
    return mix(mix(row(y, z), row(y + 1, z), fy), mix(row(y, z + 1), row(y + 1, z + 1), fy), fz);
}

std::uint8_t quantise(float v) noexcept {
    return static_cast<std::uint8_t>(std::lround(std::clamp(v, 0.0F, 1.0F) * 255.0F));
}

// Where the clouds are drawn out to, from east towards north.
constexpr float kWind = 0.6F;

// Share of its skirt that a ball has at a height above the base.
float skirt_share(float above) noexcept {
    return 1.0F - smooth(40.0F, 260.0F, above);
}

}  // namespace

FieldStyle sized(FieldStyle style, double size) noexcept {
    if (style.name == kWeather.name) {
        return style;  // its weather says how large they are
    }
    const auto s = static_cast<float>(size);
    if (style.name == kLab.name) {
        // Its field has to repeat a whole number of times over the map: once at the full size.
        style.thickness /= s > 0.8F ? 1.0F : s > 0.4F ? 2.0F : 3.0F;
        return style;
    }
    style.radius_max = std::max(style.radius_max * s, 1.2F * style.radius_min);
    style.thickness *= s;
    style.carpet *= s;
    return style;
}

const FieldStyle* find_field_style(std::string_view name) noexcept {
    for (const FieldStyle* s : {&kSmallCumulus, &kTowers, &kLab, &kWeather}) {
        if (name == s->name) {
            return s;
        }
    }
    return nullptr;
}

// --- Heaps of balls -------------------------------------------------------------------------

class CloudField::Generator {
public:
    explicit Generator(const FieldStyle& style) : style_(style), rng_(style.seed) {}

    std::vector<Ball> balls;
    std::vector<Cloud> clouds;
    std::vector<Owner> owners{static_cast<std::size_t>(kOwners) * kOwners, {-kSpanM, 0, 0, 0}};

    // Fills one copy until the clouds' circles take `cover` of it, large ones first. `alone`: only
    // with clouds that touch no other.
    void fill(float cover, bool alone) {
        const float target = cover * kTileM * kTileM;
        std::vector<float> radii;
        for (float area = taken_; area < target;) {
            const float share = std::pow(rnd(), style_.size_power);
            const float r = mix(style_.radius_min, style_.radius_max, share);
            radii.push_back(r);
            area += kCircle * r * r;
        }
        taken_ = std::max(taken_, target);
        std::sort(radii.rbegin(), radii.rend());
        for (const float r : radii) {
            const std::size_t first = clouds.size();
            place(r, alone);
            if (!alone && clouds.size() > first && r > 0.35F * style_.radius_max &&
                rnd() < style_.joined) {
                neighbours(clouds[first]);
            }
        }
    }

    // A wide closed area of low heads, `length` metres along the wind's side of east, with a row of
    // towers along its southern edge. It lies north of the place the anchor is at.
    void carpet(float length) {
        const float middle_x = 9600.0F;
        const float middle_y = 11800.0F;
        const float width = 0.62F * length;
        const auto index = static_cast<std::uint32_t>(clouds.size());
        const std::size_t first_ball = balls.size();
        clouds.push_back({middle_x, middle_y, 0.5F * width, 0.95F, 0.0F, index, true, 0.0F});
        constexpr float kApart = 450.0F;
        const auto across = static_cast<int>(length / kApart);
        const auto along = static_cast<int>(width / kApart);
        for (int j = -along; j <= along; ++j) {
            for (int i = -across; i <= across; ++i) {
                const float u = (static_cast<float>(i) + rnd(-0.45F, 0.45F)) * kApart;
                const float v = (static_cast<float>(j) + rnd(-0.45F, 0.45F)) * kApart;
                const float x = middle_x + u;
                const float y = middle_y + v;
                // Bays and tongues at its edge, broad swells on top.
                const float edge = value_noise({x / kTileM, y / kTileM, 0.3F}, gathering_) - 0.5F;
                const float far = std::hypot(2.0F * u / length, 2.0F * v / width) + 0.9F * edge;
                if (far > 1.0F) {
                    continue;
                }
                const float swell = value_noise({x / kTileM, y / kTileM, 0.7F}, gathering_);
                const float r = rnd(240.0F, 320.0F) + 130.0F * swell;
                // Almost flat in the north, from where it climbs to the towers.
                const float climb = smooth(0.35F * width, -0.4F * width, v);
                const float high =
                    (mix(40.0F, 260.0F, swell) + 650.0F * climb * climb * mix(0.6F, 1.2F, swell)) *
                    smooth(1.05F, 0.75F, far);
                grow({x, y, high, r, index, 0.0F}, 1, 1.0F);
                balls.push_back({x, y, 0.3F * r, 1.15F * r, index, 0.0F});
            }
        }
        claim(first_ball, false);
        const int towers = 4 + static_cast<int>(length / 1700.0F);
        for (int t = 0; t < towers; ++t) {
            const float u = (static_cast<float>(t) + rnd(0.2F, 0.8F)) / static_cast<float>(towers);
            // More of them, and closer, at one end: a wall.
            const float a = kPi * (1.1F + 0.75F * u * std::sqrt(u));
            const float x = middle_x + 0.46F * length * std::cos(a);
            const float y = middle_y + 0.46F * width * std::sin(a);
            grow_cloud(x, y, style_.radius_max * rnd(0.3F, 0.7F), false);
        }
        taken_ += 0.5F * kCircle * length * width / 2.0F;
    }

    // Up to `count` single fair-weather clouds in the gaps, the widest first. The small ones crowd
    // around larger ones and leave the rest of the sky clear.
    void fair_weather(int count) {
        std::vector<float> widths;
        for (int i = 0; i < count; ++i) {
            // The number of clouds falls as their width to the power of -1.7.
            const float narrow = std::pow(kFairNarrowest, -0.7F);
            const float wide = std::pow(kFairWidest, -0.7F);
            widths.push_back(std::pow(mix(narrow, wide, rnd()), -1.0F / 0.7F));
        }
        std::sort(widths.rbegin(), widths.rend());
        for (const float width : widths) {
            for (int attempt = 0; attempt < 200; ++attempt) {
                const float x = rnd() * kTileM;
                const float y = rnd() * kTileM;
                if (rnd() < fair_place(x, y, width) && fair_cloud(x, y, width)) {
                    break;
                }
            }
        }
    }

private:
    static constexpr float kCircle = kPi * 0.8F;
    static constexpr std::ptrdiff_t kMostTogether = 22;  // clouds in one cluster, shreds and all
    // How wide fair-weather clouds are (m), and how much wider their balls: the underside frays the
    // rim away.
    static constexpr float kFairNarrowest = 550.0F;
    static constexpr float kFairWidest = 2000.0F;
    static constexpr float kFairRim = 180.0F;

    // The standard distributions differ between libraries, and the clouds would with them.
    float rnd() { return std::min(static_cast<float>(rng_()) / 4294967296.0F, 0x1.fffffep-1F); }
    float rnd(float a, float b) { return a + (b - a) * rnd(); }

    // Grows more clouds into the side of one, each into that of the last or the first: an area
    // under one roof, with towers of its own here and there.
    void neighbours(const Cloud first) {
        Cloud last = first;
        const int count = 2 + static_cast<int>(rnd(0.0F, 3.0F));
        for (int i = 0; i < count; ++i) {
            const Cloud& from = rnd() < 0.6F ? last : first;
            const float r = std::max(first.r * rnd(0.4F, 0.85F), style_.radius_min);
            // Along the wind rather than across it.
            const float a = kWind + rnd(-1.0F, 1.0F) + (rnd() < 0.5F ? kPi : 0.0F);
            const float away = (from.r + r) * rnd(0.6F, 0.85F);
            const float x = std::fmod(from.x + away * std::cos(a) + kTileM, kTileM);
            const float y = std::fmod(from.y + away * std::sin(a) + kTileM, kTileM);
            const std::size_t index = clouds.size();
            grow_cloud(x, y, r, false);
            last = clouds[index];
        }
    }

    void place(float r, bool alone) {
        for (int attempt = 0; attempt < 60; ++attempt) {
            const float x = rnd() * kTileM;
            const float y = rnd() * kTileM;
            const float gather = value_noise({x / kMapM, y / kMapM, 0.5F}, gathering_);
            if (rnd() < style_.clump * smooth(0.62F, 0.36F, gather)) {
                continue;
            }
            const bool free = std::none_of(clouds.begin(), clouds.end(), [&](const Cloud& c) {
                float dx = std::abs(c.x - x);
                float dy = std::abs(c.y - y);
                dx = std::min(dx, kTileM - dx);
                dy = std::min(dy, kTileM - dy);
                const float least = (c.r + r) * style_.gap;
                return dx * dx + dy * dy < least * least;
            });
            if (!free) {
                continue;
            }
            if (grow_cloud(x, y, r, alone)) {
                return;
            }
        }
    }

    // One cloud with its shreds, joined with what it touches; if it has to be alone and is not,
    // false.
    bool grow_cloud(float x, float y, float r, bool alone) {
        const float big = std::clamp(
            (r - style_.radius_min) / (style_.radius_max - style_.radius_min), 0.0F, 1.0F);
        float height =
            r * style_.aspect * rnd(1.0F - style_.height_spread, 1.0F + style_.height_spread);
        height = std::min(height, style_.thickness * rnd(0.80F, 0.97F));
        const bool dying = rnd() < style_.decaying * (1.3F - big);
        const float solid = dying ? rnd(0.35F, 0.7F) : rnd(0.85F, 1.0F);
        const auto index = static_cast<std::uint32_t>(clouds.size());
        const std::size_t first_ball = balls.size();
        // Only few grow into towers, and only large ones press down onto the layer below, where
        // they get a foot. The others are wide heaps, about a third as tall as they are wide.
        const bool towering = !dying && rnd() < style_.towering * big;
        const bool pressed = towering || rnd() < style_.pressed * smooth(0.45F, 0.9F, big);
        const float skirt = pressed ? style_.skirt * std::min(1.0F, r / 450.0F) : 0.0F;
        const float lift = pressed ? 0.0F : lift_at(x, y);
        clouds.push_back({x, y, r, solid, skirt, index, pressed, lift});
        if (towering) {
            heap(x, y, r, height, skirt);
        } else {
            mound(x, y, r, 2.0F * r * rnd(0.26F, 0.44F), mix(1.3F, style_.stretch + 0.9F, rnd()),
                  lift);
        }
        if (!claim(first_ball, alone)) {
            clouds.pop_back();
            balls.resize(first_ball);
            return false;
        }
        if (!alone && !dying) {
            scraps(x, y, r);
        }
        return true;
    }

    // Shreds beside a cloud, that have come loose or are only beginning: thin, each a cloud of its
    // own.
    void scraps(float x, float y, float radius) {
        const int count = static_cast<int>(rnd() * (1.5F + radius / 350.0F));
        for (int i = 0; i < count; ++i) {
            const float a = rnd(0.0F, 2.0F * kPi);
            const float away = radius * rnd(1.0F, 1.6F) + 150.0F;
            const float r = rnd(130.0F, 330.0F);
            const float at_x = std::fmod(x + away * std::cos(a) + kTileM, kTileM);
            const float at_y = std::fmod(y + away * std::sin(a) + kTileM, kTileM);
            const auto index = static_cast<std::uint32_t>(clouds.size());
            const std::size_t first_ball = balls.size();
            const float low = std::min(rnd(0.0F, 1.5F) * r, 350.0F);
            clouds.push_back({at_x, at_y, r, rnd(0.55F, 0.9F), 0.0F, index, false, low});
            mound(at_x, at_y, r, r * rnd(0.7F, 1.2F), rnd(1.3F, 3.0F), low);
            if (!claim(first_ball, false)) {
                clouds.pop_back();
                balls.resize(first_ball);
            }
        }
    }

    // How good a place is for a fair-weather cloud, 0..1.
    float fair_place(float x, float y, float width) const {
        const float small = smooth(1100.0F, 700.0F, width);
        float beside = kTileM;  // m from the side of the nearest larger cloud
        for (const Cloud& c : clouds) {
            if (2.0F * c.r < 1.3F * width) {
                continue;
            }
            float dx = std::abs(c.x - x);
            float dy = std::abs(c.y - y);
            dx = std::min(dx, kTileM - dx);
            dy = std::min(dy, kTileM - dy);
            beside = std::min(beside, std::hypot(dx, dy) - c.r - 0.5F * width);
        }
        const float crowded = mix(0.1F, 1.0F, smooth(3000.0F, 1200.0F, beside));
        const float apart = smooth(300.0F, 1800.0F, beside);
        return mix(apart, crowded, small);
    }

    // One of them, alone: a low heap, a little longer along the wind, and over some one modest
    // tower. If it would touch another cloud, false.
    bool fair_cloud(float x, float y, float width) {
        const auto index = static_cast<std::uint32_t>(clouds.size());
        const std::size_t first_ball = balls.size();
        const float radius = 0.5F * width + kFairRim;
        // Small ones are flat, only larger ones grow tall.
        // But for some that are just rising, as tall as wide.
        const bool rising = rnd() < 0.33F;
        const float depth = std::max(210.0F + width * (0.12F + 0.1375e-3F * width),
                                     rising ? std::min(0.75F * width, 750.0F) : 0.0F) *
                            rnd(0.85F, 1.15F);
        const float solid =
            !rising && rnd() < 1.6F * style_.decaying ? rnd(0.15F, 0.5F) : rnd(0.85F, 1.0F);
        const float lift = lift_at(x, y);
        clouds.push_back({x, y, radius, solid, 0.0F, index, false, lift});
        mound(x, y, radius, depth, rising ? rnd(1.0F, 1.5F) : rnd(1.4F, 3.0F), lift);
        if (!claim(first_ball, true)) {
            clouds.pop_back();
            balls.resize(first_ball);
            return false;
        }
        return true;
    }

    // Calls f(texel, copy the texel is in, how far the ball reaches over it) for every map texel
    // near a ball. The cloud's own middle is in copy 0, 0.
    template <typename F>
    static void over_texels(const Ball& b, const F& f) {
        const float r = b.r + b.skirt * skirt_share(b.z - b.r - b.skirt);
        const float reach = r + kSpanM;
        const auto first = [&](float at) {
            return static_cast<int>(std::floor((at - reach) / kMapCellM));
        };
        const auto last = [&](float at) {
            return static_cast<int>(std::ceil((at + reach) / kMapCellM));
        };
        const auto copy_of = [](int i) { return (i - wrap(i, kOwners)) / kOwners; };
        for (int j = first(b.y); j <= last(b.y); ++j) {
            for (int i = first(b.x); i <= last(b.x); ++i) {
                const float dx = (static_cast<float>(i) + 0.5F) * kMapCellM - b.x;
                const float dy = (static_cast<float>(j) + 0.5F) * kMapCellM - b.y;
                f(static_cast<std::size_t>(wrap(j, kOwners)) * kOwners +
                      static_cast<std::size_t>(wrap(i, kOwners)),
                  copy_of(i), copy_of(j), r - std::hypot(dx, dy));
            }
        }
    }

    // Gives the last cloud, with its balls from `first_ball` on, the texels where it reaches
    // furthest, and joins it with the clouds it touches. False, and nothing done, if it has to be
    // alone and is not, or if the cluster would get too large: one that reached around the whole
    // copy and met itself would be cut there.
    // Two clouds touch where the detail could carry both over one map texel.
    bool claim(std::size_t first_ball, bool alone) {
        const auto index = static_cast<std::uint32_t>(clouds.size() - 1);
        const std::span<const Ball> mine = std::span{balls}.subspan(first_ball);
        struct Touched {
            std::uint32_t cluster, cloud;
            int dx, dy;            // the copy that cloud is in, from here
            int whole_x, whole_y;  // and the one its cluster counts in
        };
        std::vector<Touched> touched;
        bool twice = false;
        for (const Ball& b : mine) {
            over_texels(b, [&](std::size_t at, int copy_x, int copy_y, float over) {
                const Owner& owner = owners[at];
                if (over <= -VIPER_CLOUDS_SWING_M || owner.reach <= -VIPER_CLOUDS_SWING_M) {
                    return;
                }
                const Cloud& c = clouds[owner.cloud];
                const Touched t{c.cluster,
                                owner.cloud,
                                owner.dx + copy_x,
                                owner.dy + copy_y,
                                owner.dx + copy_x + c.dx,
                                owner.dy + copy_y + c.dy};
                const auto same =
                    std::find_if(touched.begin(), touched.end(),
                                 [&](const Touched& o) { return o.cluster == t.cluster; });
                if (same == touched.end()) {
                    touched.push_back(t);
                } else {
                    twice = twice || same->whole_x != t.whole_x || same->whole_y != t.whole_y;
                }
            });
        }
        if (alone && !touched.empty()) {
            return false;
        }
        std::ptrdiff_t together = 1;
        for (const Touched& t : touched) {
            together += std::count_if(clouds.begin(), clouds.end(),
                                      [&](const Cloud& c) { return c.cluster == t.cluster; });
        }
        if (twice || (touched.size() > 1 && together > kMostTogether)) {
            return false;
        }
        for (const Touched& t : touched) {
            join(t.cloud, index, t.dx, t.dy);
        }
        for (const Ball& b : mine) {
            over_texels(b, [&](std::size_t at, int copy_x, int copy_y, float over) {
                if (over > owners[at].reach) {
                    owners[at] = {over, index, static_cast<std::int8_t>(-copy_x),
                                  static_cast<std::int8_t>(-copy_y)};
                }
            });
        }
        return true;
    }

    // `dx`, `dy`: the copy the middle of a is in, from that of b.
    void join(std::uint32_t a, std::uint32_t b, int dx, int dy) {
        const bool keep_a = clouds[a].cluster < clouds[b].cluster;
        const std::uint32_t from = clouds[keep_a ? b : a].cluster;
        const std::uint32_t to = clouds[keep_a ? a : b].cluster;
        if (from == to) {
            return;
        }
        // From the copy the cluster of b counts in to that of a.
        const int x = dx + clouds[a].dx - clouds[b].dx;
        const int y = dy + clouds[a].dy - clouds[b].dy;
        for (Cloud& c : clouds) {
            if (c.cluster == from) {
                c.cluster = to;
                c.dx += keep_a ? x : -x;
                c.dy += keep_a ? y : -y;
            }
        }
    }

    // A ball and smaller ones on the part of it that looks up and out, `depth` times over.
    void grow(const Ball& parent, int depth, float upward) {
        balls.push_back(parent);
        if (depth == 0 || parent.r * 0.46F < style_.ball_min) {
            return;
        }
        const int count = depth >= 2 ? 11 : 8;
        const float phase = rnd();
        for (int i = 0; i < count; ++i) {
            const auto n = static_cast<float>(i);
            const float c =
                mix(1.0F, -0.35F * upward - 0.1F, (n + 0.5F) / static_cast<float>(count));
            const float a = 2.0F * kPi * (0.618034F * n + phase) + rnd(-0.4F, 0.4F);
            const float s = std::sqrt(std::max(0.0F, 1.0F - c * c));
            const float r = parent.r * mix(0.24F, 0.62F, std::pow(rnd(), 1.4F));
            const float reach = parent.r * rnd(0.72F, 0.93F);
            const Ball b{parent.x + reach * s * std::cos(a),
                         parent.y + reach * s * std::sin(a),
                         parent.z + reach * c,
                         r,
                         parent.cloud,
                         parent.skirt};
            if (b.z >= -0.3F * r) {
                grow(b, depth - 1, upward);
            }
        }
    }

    // How much higher than the lowest the bases are around here (m): the air is not the same all
    // over a sky, so they change from place to place, not from cloud to cloud.
    float lift_at(float x, float y) {
        const float n = value_noise({x / kTileM, y / kTileM, 0.15F}, airs_);
        return style_.lift * smooth(0.2F, 0.8F, n) * rnd(0.85F, 1.0F);
    }

    // A wide heap without towers: lumps in a row along the wind, each a mound of balls, one of them
    // the highest. `radius` that of a round one of the same area, `depth` from base to top, `drawn`
    // how much longer than wide.
    void mound(float x, float y, float radius, float depth, float drawn, float lift) {
        const auto cloud = static_cast<std::uint32_t>(clouds.size() - 1);
        const float half_length = radius * std::sqrt(drawn);
        const float half_width = radius / std::sqrt(drawn);
        const float heading = kWind + rnd(-0.5F, 0.5F);
        const float ca = std::cos(heading);
        const float sa = std::sin(heading);
        // Small ones are round below, too: like wool, not cut off flat.
        const float hang = 150.0F * smooth(900.0F, 350.0F, depth);
        const int lumps = std::clamp(static_cast<int>(1.6F * half_length / half_width) + 1, 2, 7);
        const float peak = rnd(-0.6F, 0.6F);
        const float bend = rnd(-0.5F, 0.5F);
        for (int i = 0; i < lumps; ++i) {
            const float u = -1.0F + (2.0F * static_cast<float>(i) + rnd(0.5F, 1.5F)) /
                                        static_cast<float>(lumps);
            const float share = (1.0F - 0.4F * u * u) * rnd(0.6F, 1.0F);
            const float wide = half_width * share;
            const float away = (u - peak) / 0.7F;
            const float tall = depth * mix(0.45F, 1.0F, std::exp(-away * away)) * std::sqrt(share);
            const float mu = 0.85F * u * half_length;
            const float mv = (bend * u * u + rnd(-0.35F, 0.35F)) * half_width;
            const int balls_here = std::clamp(static_cast<int>(wide / 55.0F), 6, 22);
            const float phase = rnd();
            for (int k = 0; k < balls_here; ++k) {
                const float rho =
                    std::sqrt((static_cast<float>(k) + 0.3F) / static_cast<float>(balls_here));
                const float a = 2.0F * kPi * (0.618034F * static_cast<float>(k) + phase);
                const float top = tall * std::sqrt(1.0F - 0.75F * rho * rho) * rnd(0.7F, 1.05F);
                const float r = std::clamp(wide * mix(0.42F, 0.24F, rho) * rnd(0.75F, 1.2F), 70.0F,
                                           std::max(0.62F * top, 75.0F));
                const float bu = mu + 1.1F * rho * wide * std::cos(a);
                const float bv = mv + 0.95F * rho * wide * std::sin(a);
                const float z = lift + hang + std::max(top - r, 0.35F * r);
                const Ball lobe{x + ca * bu - sa * bv, y + sa * bu + ca * bv, z, r, cloud, 0.0F};
                balls.push_back(lobe);
                if (z - lift - hang > 1.2F * r) {  // nothing hollow under a high one
                    balls.push_back({lobe.x, lobe.y, lift + hang + 0.45F * (z - lift - hang),
                                     std::max(r, 0.4F * top), cloud, 0.0F});
                }
                const int buds = r > 110.0F ? 5 : 2;
                const float turn = rnd();
                for (int b = 0; b < buds; ++b) {
                    const float up = rnd(0.05F, 0.9F);
                    const float at = 2.0F * kPi * (0.618034F * static_cast<float>(b) + turn);
                    const float out = 0.9F * r * std::sqrt(1.0F - up * up);
                    balls.push_back({lobe.x + out * std::cos(at), lobe.y + out * std::sin(at),
                                     z + 0.9F * r * up, r * rnd(0.3F, 0.55F), cloud, 0.0F});
                }
            }
        }
    }

    // One tower stands out, off the middle. The others are the lower the further they are from it,
    // and gather around it, so that the cloud is bulky there and falls away to its ends.
    void heap(float x, float y, float radius, float height, float skirt) {
        const auto cloud = static_cast<std::uint32_t>(clouds.size() - 1);
        const int columns =
            1 + static_cast<int>(rnd(1.0F, 2.2F) * std::sqrt(radius / (style_.turret * 450.0F)) *
                                 style_.crowd);
        // Drawn out along the wind, more or less.
        const float drawn = mix(1.0F, style_.stretch, rnd(0.35F, 1.2F));
        const float length = std::sqrt(drawn) * 1.1F;
        const float width = 1.0F / std::sqrt(drawn);
        const float heading = kWind + rnd(-0.7F, 0.7F);
        const float ca = std::cos(heading);
        const float sa = std::sin(heading);
        const float lean = rnd(0.04F, 0.22F);
        const float main_u = rnd(-0.5F, 0.5F);
        const float main_v = rnd(-0.25F, 0.25F);
        const auto place_at = [&](float u, float v) {
            const float du = u * radius * length;
            const float dv = v * radius * width;
            return std::pair{x + ca * du - sa * dv, y + sa * du + ca * dv};
        };
        for (int t = 0; t < columns; ++t) {
            const bool main = t == 0;
            float u = main_u;
            float v = main_v;
            if (!main) {
                const float a = rnd(0.0F, 2.0F * kPi);
                const float away = std::pow(rnd(), 0.8F);
                u = std::clamp(main_u + away * 1.25F * std::cos(a), -0.95F, 0.95F);
                v = std::clamp(main_v + away * 0.9F * std::sin(a), -0.7F, 0.7F);
            }
            const float far = std::hypot(u - main_u, v - main_v);
            const auto [tx, ty] = place_at(u, v);
            const float top = height * (main ? 1.0F
                                             : std::max(1.0F - 0.75F * far, 0.2F) *
                                                   (t < 3 ? rnd(0.7F, 1.0F) : rnd(0.35F, 0.95F)));
            float foot = radius * style_.turret *
                         (main ? 1.0F : rnd(0.45F, 1.0F) * (1.0F - 0.35F * std::min(far, 1.0F)));
            foot = std::min(foot, std::max(top * 0.48F, 0.3F * foot));
            // A rising column: a wide foot, a waist, a bulging head.
            const float head = top - foot * 0.8F;
            for (float z = std::min(top - foot, 0.25F * foot);;) {
                const float f = std::clamp(z / std::max(head, 1.0F), 0.0F, 1.0F);
                float r = foot * (1.0F - style_.taper * f) * rnd(0.68F, 1.12F);
                r = std::min(r, std::max(top - z, 0.5F * foot) * 1.05F);
                const float bx = tx + lean * z + rnd(-0.45F, 0.45F) * r;
                const float by = ty + rnd(-0.45F, 0.45F) * r;
                grow({bx, by, z, r, cloud, skirt}, 2, f > 0.6F ? 0.6F : 1.0F);
                // A smaller one bulges out beside it, or the column would look turned on a lathe.
                const float side = rnd(0.0F, 2.0F * kPi);
                const float bud = r * rnd(0.45F, 0.75F);
                grow({bx + 0.8F * r * std::cos(side), by + 0.8F * r * std::sin(side),
                      std::max(z - rnd(0.0F, 0.6F) * r, 0.2F * bud), bud, cloud, skirt},
                     1, 1.0F);
                if (z >= head) {
                    break;
                }
                z = std::min(z + r * 0.75F, std::max(head, z + 1.0F));
            }
        }
        // Low heaps around them, so that the base is the widest part.
        const int low = 5 + static_cast<int>(radius * style_.stretch / 260.0F);
        for (int i = 0; i < low; ++i) {
            const float a = 2.0F * kPi * (static_cast<float>(i) + rnd()) / static_cast<float>(low);
            const float rho = std::sqrt(rnd(0.02F, 0.9F));
            const float r = radius * rnd(0.10F, 0.34F);
            const auto [bx, by] =
                place_at(mix(main_u, 0.0F, rho) + rho * std::cos(a), rho * std::sin(a));
            grow({bx, by, rnd(0.0F, 0.5F) * r, r, cloud, skirt}, 1, 1.0F);
        }
    }

    FieldStyle style_;
    std::mt19937 rng_;
    Lattice gathering_{18, 91};
    Lattice airs_{3, 57};
    float taken_ = 0.0F;
};

CloudField::CloudField(const FieldStyle& style)
    : style_(style),
      layers_(static_cast<std::uint32_t>(
          std::ceil((style.thickness + VIPER_CLOUDS_SHAPE_ROOM_M) / kCellM))) {
    Generator g{style};
    if (style.carpet > 0.0F) {
        g.carpet(style.carpet);
    }
    g.fill(style.cover, false);
    g.fair_weather(style.fair);
    const std::size_t first_spare = g.clouds.size();
    g.fill(style.spare_cover, true);
    clouds_ = std::move(g.clouds);
    owners_ = std::move(g.owners);
    bake_shape(g.balls);
    complete_owners();
    order_places(first_spare);
}

namespace {

// Mixes every cell of the shape with its neighbours, 1 3 1 along each axis. The balls meet in
// creases far finer than a cell; read linearly between cells those show as a grid of straight
// streaks.
void smooth(std::vector<float>& cells, int layers) {
    constexpr auto kRow = static_cast<std::size_t>(kShape);
    std::vector<float> from;
    for (int axis = 0; axis < 3; ++axis) {
        from = cells;
        parallel_for(layers, [&](int z) {
            const auto at = [&](int y, int layer) {
                const int l = std::clamp(layer, 0, layers - 1);
                return &from[(static_cast<std::size_t>(l) * kRow +
                              static_cast<std::size_t>(wrap(y, kShape))) *
                             kRow];
            };
            for (int y = 0; y < kShape; ++y) {
                const float* here = at(y, z);
                const float* before = axis == 1 ? at(y - 1, z) : axis == 2 ? at(y, z - 1) : here;
                const float* after = axis == 1 ? at(y + 1, z) : axis == 2 ? at(y, z + 1) : here;
                float* out =
                    &cells[(static_cast<std::size_t>(z) * kRow + static_cast<std::size_t>(y)) *
                           kRow];
                for (int x = 0; x < kShape; ++x) {
                    const int left = axis == 0 ? wrap(x - 1, kShape) : x;
                    const int right = axis == 0 ? wrap(x + 1, kShape) : x;
                    out[x] = 0.6F * here[x] + 0.2F * (before[left] + after[right]);
                }
            }
        });
    }
}

// Bends the heaps and cuts into them, `torn` metres at the most either way: balls alone meet in a
// neat pile, but a real cloud is stirred by the air, and dry air eats lanes into it.
void tear(std::vector<float>& cells, int layers, float torn) {
    constexpr auto kRow = static_cast<std::size_t>(kShape);
    const std::vector<float> from = cells;
    const Lattice wide_x{20, 301};
    const Lattice wide_y{20, 302};
    const Lattice wide_z{20, 303};
    const Lattice close_x{47, 304};
    const Lattice close_y{47, 305};
    const Lattice lanes{16, 306};
    const Lattice bites{53, 307};
    const auto read = [&](float x, float y, float z) {
        const float fx = std::floor(x);
        const float fy = std::floor(y);
        const float fz = std::floor(z);
        const auto cell = [&](int i, int j, int k) {
            const auto l =
                static_cast<std::size_t>(std::clamp(static_cast<int>(fz) + k, 0, layers - 1));
            const auto row = static_cast<std::size_t>(wrap(static_cast<int>(fy) + j, kShape));
            const auto at = static_cast<std::size_t>(wrap(static_cast<int>(fx) + i, kShape));
            return from[(l * kRow + row) * kRow + at];
        };
        const auto line = [&](int j, int k) { return mix(cell(0, j, k), cell(1, j, k), x - fx); };
        return mix(mix(line(0, 0), line(1, 0), y - fy), mix(line(0, 1), line(1, 1), y - fy),
                   z - fz);
    };
    parallel_for(kShape, [&](int y) {
        for (int z = 0; z < layers; ++z) {
            const float above =
                (static_cast<float>(z) + 0.5F) * kCellM - VIPER_CLOUDS_SHAPE_FLOOR_M;
            const float free = smooth(0.0F, 400.0F, above);  // the base stays level
            for (int x = 0; x < kShape; ++x) {
                const std::size_t c =
                    (static_cast<std::size_t>(z) * kRow + static_cast<std::size_t>(y)) * kRow +
                    static_cast<std::size_t>(x);
                if (from[c] <= -kSpanM) {
                    continue;  // no surface as near as the bending reaches
                }
                const F3 p{(static_cast<float>(x) + 0.5F) / static_cast<float>(kShape),
                           (static_cast<float>(y) + 0.5F) / static_cast<float>(kShape),
                           (static_cast<float>(z) + 0.5F) / static_cast<float>(kShape)};
                const auto swing = [&](const Lattice& lattice) {
                    return 2.0F * value_noise(p, lattice) - 1.0F;
                };
                const float dx = torn * (0.75F * swing(wide_x) + 0.4F * swing(close_x));
                const float dy = torn * (0.75F * swing(wide_y) + 0.4F * swing(close_y));
                const float dz = 0.6F * free * torn * swing(wide_z);
                const float d =
                    read(static_cast<float>(x) + dx / kCellM, static_cast<float>(y) + dy / kCellM,
                         static_cast<float>(z) + dz / kCellM);
                const float lane = smooth(0.22F, 0.0F, std::abs(swing(lanes)));
                const float bite = smooth(0.05F, 0.7F, swing(bites));
                cells[c] = d - torn * (0.55F * lane + 0.5F * bite) * mix(0.35F, 1.0F, free);
            }
        }
    });
    // Bent distances can be too large, and a ray would step over what is there: none may be further
    // from the surface than its neighbour and the way to it.
    std::vector<float> last;
    for (int pass = 0; pass < 6; ++pass) {
        last = cells;
        parallel_for(layers, [&](int z) {
            const auto at = [&](int i, int j, int k) {
                return last[(static_cast<std::size_t>(std::clamp(k, 0, layers - 1)) * kRow +
                             static_cast<std::size_t>(wrap(j, kShape))) *
                                kRow +
                            static_cast<std::size_t>(wrap(i, kShape))];
            };
            for (int y = 0; y < kShape; ++y) {
                for (int x = 0; x < kShape; ++x) {
                    float& d =
                        cells[(static_cast<std::size_t>(z) * kRow + static_cast<std::size_t>(y)) *
                                  kRow +
                              static_cast<std::size_t>(x)];
                    if (d < 0.0F) {
                        const float next =
                            std::max({at(x - 1, y, z), at(x + 1, y, z), at(x, y - 1, z),
                                      at(x, y + 1, z), at(x, y, z - 1), at(x, y, z + 1)});
                        d = std::max(d, std::min(next, 0.0F) - kCellM);
                    }
                }
            }
        });
    }
}

}  // namespace

void CloudField::bake_shape(const std::vector<Ball>& balls) {
    const auto layers = static_cast<int>(layers_);
    const auto row = static_cast<std::size_t>(kShape);
    std::vector<float> dist(row * row * layers_, -kSpanM);
    constexpr float floor_z = -VIPER_CLOUDS_SHAPE_FLOOR_M;
    // Every thread draws all balls into its own rows.
    constexpr int kBands = 64;
    parallel_for(kBands, [&](int band) {
        const int row0 = band * kShape / kBands;
        const int row1 = (band + 1) * kShape / kBands;
        for (const Ball& b : balls) {
            const float reach = b.r + b.skirt + kSpanM;
            const auto first = [&](float at) {
                return static_cast<int>(std::floor((at - reach) / kCellM));
            };
            const auto last = [&](float at) {
                return static_cast<int>(std::ceil((at + reach) / kCellM));
            };
            const int k0 = std::max(first(b.z - floor_z), 0);
            const int k1 = std::min(last(b.z - floor_z), layers - 1);
            for (int j = first(b.y); j <= last(b.y); ++j) {
                const int y = wrap(j, kShape);
                if (y < row0 || y >= row1) {
                    continue;
                }
                const float dy = (static_cast<float>(j) + 0.5F) * kCellM - b.y;
                for (int k = k0; k <= k1; ++k) {
                    const float above = (static_cast<float>(k) + 0.5F) * kCellM + floor_z;
                    const float r = b.r + b.skirt * skirt_share(above);
                    const float dz = above - b.z;
                    const float rest = reach * reach - dy * dy - dz * dz;
                    if (rest <= 0.0F) {
                        continue;
                    }
                    float* line =
                        &dist[(static_cast<std::size_t>(k) * row + static_cast<std::size_t>(y)) *
                              row];
                    const float half = std::sqrt(rest);
                    const auto i0 = static_cast<int>(std::floor((b.x - half) / kCellM));
                    const auto i1 = static_cast<int>(std::ceil((b.x + half) / kCellM));
                    for (int i = i0; i <= i1; ++i) {
                        const float dx = (static_cast<float>(i) + 0.5F) * kCellM - b.x;
                        float& d = line[wrap(i, kShape)];
                        d = std::max(d, r - std::sqrt(dx * dx + dy * dy + dz * dz));
                    }
                }
            }
        }
    });
    if (style_.torn > 0.0F) {
        tear(dist, layers, style_.torn);
    }
    smooth(dist, layers);
    shape_.resize(dist.size());
    constexpr std::size_t kTexels = static_cast<std::size_t>(kOwners) * kOwners;
    highest_.assign(kTexels * (1 + kLaneLayers), -kSpanM);
    parallel_for(kOwners, [&](int my) {
        for (int y = my * kShapePerMap; y < (my + 1) * kShapePerMap; ++y) {
            for (int k = 0; k < layers; ++k) {
                const float above = (static_cast<float>(k) + 0.5F) * kCellM + floor_z;
                // The heights of the lanes this cell is above, or beside.
                std::size_t reached = 1;
                while (reached < kLaneLayers &&
                       gpu::cloud_lane_height(static_cast<float>(reached), style_.thickness) <
                           above + kCellM) {
                    ++reached;
                }
                const std::size_t line =
                    (static_cast<std::size_t>(k) * row + static_cast<std::size_t>(y)) * row;
                for (int x = 0; x < kShape; ++x) {
                    const std::size_t c = line + static_cast<std::size_t>(x);
                    shape_[c] = quantise((dist[c] + kSpanM) / (2.0F * kSpanM));
                    // Under the base, the distance to the base.
                    const float d = std::min(dist[c], above);
                    const std::size_t texel = static_cast<std::size_t>(my) * kOwners +
                                              static_cast<std::size_t>(x / kShapePerMap);
                    highest_[texel] = std::max(highest_[texel], d);
                    for (std::size_t l = 0; l < reached; ++l) {
                        float& most = highest_[(l + 1) * kTexels + texel];
                        most = std::max(most, d);
                    }
                }
            }
        }
    });
}

// Away from all balls a texel belongs to the nearest cloud, in that one's radii.
void CloudField::complete_owners() {
    const auto nearest_copy = [](float& d) -> std::int8_t {
        if (d > kTileM / 2.0F) {
            d -= kTileM;
            return 1;
        }
        if (d < -kTileM / 2.0F) {
            d += kTileM;
            return -1;
        }
        return 0;
    };
    parallel_for(kOwners, [&](int j) {
        for (int i = 0; i < kOwners; ++i) {
            Owner& owner =
                owners_[static_cast<std::size_t>(j) * kOwners + static_cast<std::size_t>(i)];
            if (owner.reach > -kSpanM) {
                continue;
            }
            float best = 1e9F;
            for (std::size_t c = 0; c < clouds_.size(); ++c) {
                const Cloud& q = clouds_[c];
                float dx = (static_cast<float>(i) + 0.5F) * kMapCellM - q.x;
                float dy = (static_cast<float>(j) + 0.5F) * kMapCellM - q.y;
                const std::int8_t over_x = nearest_copy(dx);
                const std::int8_t over_y = nearest_copy(dy);
                const float e = (dx * dx + dy * dy) / (q.r * q.r);
                if (e < best) {
                    best = e;
                    owner = {-kSpanM, static_cast<std::uint32_t>(c), over_x, over_y};
                }
            }
        }
    });
}

namespace {

// How much smaller a cluster is in one copy than in the shape, as a share of 2 kSpanM: none in the
// first copy, a little in the others. `radius`: of its first cloud, the largest.
float drawn_in(std::uint32_t cluster, std::uint32_t copy, float radius) noexcept {
    if (copy == 0) {
        return 0.0F;
    }
    const auto x = static_cast<int>(copy) % kCopies;
    const auto y = static_cast<int>(copy) / kCopies;
    const std::uint32_t h = hash3(x, y, static_cast<int>(cluster), 1234);
    return 0.12F * unit(h * 33U + 1U) * std::min(1.0F, radius / 900.0F);
}

}  // namespace

// The order in which clusters appear as the coverage grows, and the share of the sky each adds.
void CloudField::order_places(std::size_t first_spare) {
    constexpr float kByChance = 0.3F;
    constexpr std::uint32_t kAll = kCopies * kCopies;
    // The sky each covers.
    std::vector<std::vector<float>> above(clouds_.size());
    for (std::size_t t = 0; t < owners_.size(); ++t) {
        if (highest_[t] > kCoveredM) {
            above[clouds_[owners_[t].cloud].cluster].push_back(highest_[t]);
        }
    }
    std::size_t widest = 1;
    for (const std::vector<float>& a : above) {
        widest = std::max(widest, a.size());
    }
    std::vector<double> rank;
    for (std::uint32_t copy = 0; copy < kAll; ++copy) {
        for (std::uint32_t c = 0; c < clouds_.size(); ++c) {
            if (clouds_[c].cluster != c) {
                continue;
            }
            const std::uint32_t h =
                hash3(static_cast<int>(copy) % kCopies, static_cast<int>(copy) / kCopies,
                      static_cast<int>(c), 1234);
            const bool absent = copy != 0 && unit(h) < style_.absent;
            const bool spare = c >= first_spare || absent;
            // A sky with little cloud has small ones, and the largest come last. Not strictly, or
            // every copy would have the same.
            const float wide =
                std::sqrt(static_cast<float>(above[c].size()) / static_cast<float>(widest));
            rank.push_back(static_cast<double>(mix(wide, unit(h * 77U + 5U), kByChance)) +
                           (spare ? 1.0 : 0.0));
            places_.push_back({c, copy, 0.0});
        }
    }
    for (Place& p : places_) {
        const float cut =
            kCoveredM + 2.0F * kSpanM * drawn_in(p.cluster, p.copy, clouds_[p.cluster].r);
        const std::vector<float>& a = above[p.cluster];
        p.covered = static_cast<double>(
            std::count_if(a.begin(), a.end(), [cut](float h) { return h > cut; }));
    }
    std::vector<std::size_t> order(places_.size());
    for (std::size_t i = 0; i < order.size(); ++i) {
        order[i] = i;
    }
    std::sort(order.begin(), order.end(), [&rank](std::size_t a, std::size_t b) {
        return rank[a] != rank[b] ? rank[a] < rank[b] : a < b;
    });
    std::vector<Place> sorted;
    sorted.reserve(places_.size());
    double sum = 0.0;
    for (const std::size_t i : order) {
        sum += places_[i].covered / (static_cast<double>(kMap) * kMap);
        sorted.push_back({places_[i].cluster, places_[i].copy, sum});
    }
    places_ = std::move(sorted);
    greatest_ = sum;
}

namespace {

// The mean over 11 map texels in a row, for every texel. `step`: from one to the next in the row;
// `line`: from one row to the next.
std::vector<float> spread(const std::vector<float>& from, int step, int line) {
    constexpr int kReach = 5;
    std::vector<float> to(from.size());
    parallel_for(kMap, [&](int j) {
        const auto at = [&](int i) {
            return static_cast<std::size_t>(j) * static_cast<std::size_t>(line) +
                   static_cast<std::size_t>(wrap(i, kMap)) * static_cast<std::size_t>(step);
        };
        float sum = 0.0F;
        for (int i = -kReach; i <= kReach; ++i) {
            sum += from[at(i)];
        }
        for (int i = 0; i < kMap; ++i) {
            to[at(i)] = std::max(sum, 0.0F) / static_cast<float>(2 * kReach + 1);
            sum += from[at(i + kReach + 1)] - from[at(i - kReach)];
        }
    });
    return to;
}

}  // namespace

CloudField::Map CloudField::map(double coverage) const {
    const auto n = static_cast<std::size_t>(kMap);
    const std::size_t clouds = clouds_.size();
    std::vector<std::uint8_t> present(clouds * kCopies * kCopies, 0);
    for (const Place& p : places_) {
        if (coverage <= 0.0 || p.covered > coverage) {
            break;
        }
        present[p.copy * clouds + p.cluster] = 1;
    }
    struct Texel {
        float cut, solid;
        bool present;
        bool foot;
        float lift;
    };
    std::vector<Texel> raw(n * n);
    parallel_for(kMap, [&](int j) {
        for (int i = 0; i < kMap; ++i) {
            const std::size_t t = static_cast<std::size_t>(j % kOwners) * kOwners +
                                  static_cast<std::size_t>(i % kOwners);
            const Owner& owner = owners_[t];
            const Cloud& cloud = clouds_[owner.cloud];
            const int cx = wrap(i / kOwners + owner.dx + cloud.dx, kCopies);
            const int cy = wrap(j / kOwners + owner.dy + cloud.dy, kCopies);
            const auto copy = static_cast<std::uint32_t>(cy * kCopies + cx);
            const std::uint32_t cluster = cloud.cluster;
            const bool there = present[copy * clouds + cluster] != 0;
            raw[static_cast<std::size_t>(j) * n + static_cast<std::size_t>(i)] = {
                there ? drawn_in(cluster, copy, clouds_[cluster].r) : 1.0F, cloud.solid, there,
                cloud.foot, cloud.lift / gpu::CLOUD_LIFT_M};
        }
    });

    // How near a cloud with a foot is, 1 well inside, a half at its edge, 0 about 1 km beside it,
    // for the thin layer around the bases.
    std::vector<float> near(n * n);
    for (std::size_t i = 0; i < near.size(); ++i) {
        const std::size_t t = i / n % kOwners * kOwners + i % n % kOwners;
        near[i] = raw[i].present && raw[i].foot && owners_[t].reach > 0.0F ? 1.0F : 0.0F;
    }
    for (int pass = 0; pass < 3; ++pass) {
        near = spread(near, 1, static_cast<int>(n));
        near = spread(near, static_cast<int>(n), 1);
    }

    std::vector<std::uint8_t> out(n * n * 4);
    std::vector<float> metres(n * n);  // how far the surface is drawn in
    parallel_for(kMap, [&](int j) {
        for (int i = 0; i < kMap; ++i) {
            Texel sum{0.0F, 0.0F, false, false, 0.0F};
            for (int b = -1; b <= 1; ++b) {
                for (int a = -1; a <= 1; ++a) {
                    const Texel& r = raw[static_cast<std::size_t>(wrap(j + b, kMap)) * n +
                                         static_cast<std::size_t>(wrap(i + a, kMap))];
                    sum.cut += r.cut / 9.0F;
                    sum.solid += r.solid / 9.0F;
                }
            }
            const std::size_t at = static_cast<std::size_t>(j) * n + static_cast<std::size_t>(i);
            // The step from a cloud that is there to one that is not lies on the empty side, or a
            // neighbour left out would take a bite from it.
            sum.cut = raw[at].present ? raw[at].cut : sum.cut;
            out[at * 4] = quantise(sum.cut);
            out[at * 4 + 1] = quantise(sum.solid);
            out[at * 4 + 2] = quantise(near[at]);
            out[at * 4 + 3] = quantise(raw[at].lift);
            metres[at] = 2.0F * kSpanM * sum.cut;
        }
    });
    return {std::move(out), lanes(metres, near)};
}

// A lane is taken for free by the cells its rays may be in. With steps to the side and to the
// corner of a cell, from any cell's middle to middles in its eighth, no ray is farther from one of
// them than half a cell, and it may start half a cell from the first: a middle counts as cloudy
// with cloud less than a cell away along both axes.
std::vector<std::uint8_t> CloudField::lanes(const std::vector<float>& drawn_in,
                                            const std::vector<float>& near) const {
    constexpr std::size_t kSlice = kLaneSide * kLaneSide;
    constexpr std::size_t kTexels = static_cast<std::size_t>(kOwners) * kOwners;
    // The cells whose middle is that near to a map texel, before and after its own.
    constexpr int kNear = kMapPerLane / 2;
    std::vector<std::uint8_t> out(kSlice * kEighths * kLaneLayers);
    parallel_for(kLaneLayers, [&](int layer) {
        const float* highest = &highest_[static_cast<std::size_t>(layer + 1) * kTexels];
        std::vector<std::uint8_t> cloudy(kSlice, 0);
        for (int j = 0; j < kMap; ++j) {
            for (int i = 0; i < kMap; ++i) {
                const float d =
                    highest[static_cast<std::size_t>(j % kOwners) * kOwners +
                            static_cast<std::size_t>(i % kOwners)] -
                    drawn_in[static_cast<std::size_t>(j) * kMap + static_cast<std::size_t>(i)];
                // The foot of the clouds is not in the shape; it stays under the second height.
                const bool foot =
                    layer == 0 &&
                    2.0F * near[static_cast<std::size_t>(j) * kMap + static_cast<std::size_t>(i)] >
                        gpu::FOOT_BEGINS;
                if (d <= -VIPER_CLOUDS_CLEAR_M && !foot) {
                    continue;
                }
                for (const int y : {(j - kNear), (j + kNear)}) {
                    for (const int x : {(i - kNear), (i + kNear)}) {
                        cloudy[static_cast<std::size_t>(wrap(y, kMap) / kMapPerLane) * kLaneSide +
                               static_cast<std::size_t>(wrap(x, kMap) / kMapPerLane)] = 1;
                    }
                }
            }
        }
        // For each eighth its two steps: straight along an axis, and to a corner. In cells, along
        // (`u`) and across (`v`) the axis of the straight one.
        struct Steps {
            bool north;  // the axis
            int along, across;
        };
        constexpr std::array<Steps, kEighths> kSteps{{{false, 1, 1},
                                                      {true, 1, 1},
                                                      {true, 1, -1},
                                                      {false, -1, 1},
                                                      {false, -1, -1},
                                                      {true, -1, -1},
                                                      {true, -1, 1},
                                                      {false, 1, -1}}};
        constexpr float kMost = VIPER_CLOUDS_LANE_REACH_M / kLaneCellM * 1.1F;
        std::vector<float> steps(kSlice);
        for (std::size_t eighth = 0; eighth < kEighths; ++eighth) {
            const Steps& s = kSteps[eighth];
            const auto cell = [&s](int u, int v) {
                return s.north
                           ? static_cast<std::size_t>(u) * kLaneSide + static_cast<std::size_t>(v)
                           : static_cast<std::size_t>(v) * kLaneSide + static_cast<std::size_t>(u);
            };
            std::fill(steps.begin(), steps.end(), kMost);
            // Against the lane, twice around: the field repeats.
            for (int k = 2 * kLane - 1; k >= 0; --k) {
                const int u = wrap(s.along * k, kLane);
                const int next = wrap(u + s.along, kLane);
                for (int v = 0; v < kLane; ++v) {
                    const std::size_t here = cell(u, v);
                    steps[here] = cloudy[here] != 0
                                      ? 0.0F
                                      : std::min({kMost, steps[cell(next, v)] + 1.0F,
                                                  steps[cell(next, wrap(v + s.across, kLane))] +
                                                      std::numbers::sqrt2_v<float>});
                }
            }
            // As the crow flies it can be this much shorter than in steps.
            constexpr float kShorter = 0.9238F;
            std::uint8_t* slice =
                &out[(static_cast<std::size_t>(layer) * kEighths + eighth) * kSlice];
            for (std::size_t c = 0; c < kSlice; ++c) {
                const float lane = steps[c] * kShorter * kLaneCellM / VIPER_CLOUDS_LANE_REACH_M;
                slice[c] = static_cast<std::uint8_t>(std::min(lane, 1.0F) * 255.0F);
            }
        }
    });
    return out;
}

// --- Detail ---------------------------------------------------------------------------------

std::vector<std::uint8_t> bake_detail() {
    constexpr int kSize = VIPER_CLOUDS_DETAIL_SIZE;
    const std::array<Lattice, 3> bulge{Lattice{4, 1}, Lattice{9, 2}, Lattice{19, 3}};
    const std::array<Lattice, 4> curl{Lattice{4, 70}, Lattice{8, 71}, Lattice{16, 72},
                                      Lattice{31, 73}};
    const Lattice heads{VIPER_CLOUDS_DETAIL_HEADS, 5};
    using Shift = std::array<Lattice, 3>;
    const auto shift = [](int freq, std::uint32_t seed) {
        return Shift{Lattice{freq, seed}, Lattice{freq, seed + 1U}, Lattice{freq, seed + 2U}};
    };
    const Shift gentle = shift(6, 40);
    const Shift wide = shift(4, 50);
    const Shift narrow = shift(9, 60);
    const auto moved = [](F3 q, F3 p, const Shift& by, float amount) {
        return F3{q.x + (value_noise(p, by[0]) - 0.5F) * amount,
                  q.y + (value_noise(p, by[1]) - 0.5F) * amount,
                  q.z + (value_noise(p, by[2]) - 0.5F) * amount};
    };

    std::vector<std::uint8_t> out(static_cast<std::size_t>(kSize) * kSize * kSize * 4);
    parallel_for(kSize, [&](int z) {
        std::size_t at = static_cast<std::size_t>(z) * kSize * kSize * 4;
        for (int y = 0; y < kSize; ++y) {
            for (int x = 0; x < kSize; ++x) {
                const F3 p{(static_cast<float>(x) + 0.5F) / kSize,
                           (static_cast<float>(y) + 0.5F) / kSize,
                           (static_cast<float>(z) + 0.5F) / kSize};
                const F3 q = moved(p, p, gentle, 0.05F);
                const F3 w = moved(moved(p, p, wide, 0.22F), p, narrow, 0.10F);
                float threads = 0.0F;
                float weight = 0.5F;
                for (const Lattice& l : curl) {
                    threads += weight * (1.0F - std::abs(2.0F * value_noise(w, l) - 1.0F));
                    weight *= 0.55F;
                }
                out[at++] = quantise(0.52F * domes(q, bulge[0]) + 0.30F * domes(q, bulge[1]) +
                                     0.18F * domes(q, bulge[2]));
                out[at++] = quantise(threads / 1.05F);
                out[at++] = quantise(domes(q, heads));
                out[at++] = 0;
            }
        }
    });

    std::size_t from = 0;
    for (int size = kSize / 2; size > kSize >> VIPER_CLOUDS_DETAIL_LEVELS; size /= 2) {
        const auto twice = static_cast<std::size_t>(size) * 2;
        const std::size_t next = out.size();
        for (int z = 0; z < size; ++z) {
            for (int y = 0; y < size; ++y) {
                for (int x = 0; x < size; ++x) {
                    for (std::size_t c = 0; c < 4; ++c) {
                        unsigned sum = 4;
                        for (std::size_t k = 0; k < 8; ++k) {
                            const std::size_t i = static_cast<std::size_t>(x) * 2 + (k & 1U);
                            const std::size_t j =
                                static_cast<std::size_t>(y) * 2 + ((k >> 1U) & 1U);
                            const std::size_t l = static_cast<std::size_t>(z) * 2 + (k >> 2U);
                            sum += out[from + ((l * twice + j) * twice + i) * 4 + c];
                        }
                        out.push_back(static_cast<std::uint8_t>(sum / 8U));
                    }
                }
            }
        }
        from = next;
    }
    return out;
}

}  // namespace viper::render::clouds
