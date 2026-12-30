// The sun maps' maths (stress_shadow.hpp): the CPU form of the caster
// projection, the cull and the lookup, checked against rays cast at boxes.
#include "test_harness.hpp"

#include <viper/core/pcg.hpp>
#include <viper/render/stress_shadow.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <numbers>
#include <span>
#include <vector>

using namespace viper;
using namespace viper::render;
using namespace viper::render::stress;

namespace {

struct Box {
    float3 lo, hi;
};

constexpr double kD2R = std::numbers::pi / 180.0;

sim::Vec3 sun_at(double elevation_deg, double azimuth_deg) {
    const double e = elevation_deg * kD2R;
    const double a = azimuth_deg * kD2R;
    return {std::cos(e) * std::sin(a), std::cos(e) * std::cos(a), std::sin(e)};
}

SunMapsInput input(double elevation_deg) {
    SunMapsInput in;
    in.sun = sun_at(elevation_deg, 130.0);
    in.eye = {3.3, -7.7, 40.0};
    in.height_agl = 40.0;
    in.z_min = -10.0;
    in.z_max = 60.0;
    return in;
}

bool ray_hits(const Box& b, const float3& from, const sim::Vec3& dir) {
    double t0 = 0.0;
    double t1 = 1e9;
    const auto wide = [](const float3& v) {
        return std::array<double, 3>{static_cast<double>(v.x), static_cast<double>(v.y),
                                     static_cast<double>(v.z)};
    };
    const std::array<double, 3> o = wide(from);
    const std::array<double, 3> d{dir.x, dir.y, dir.z};
    const std::array<double, 3> lo = wide(b.lo);
    const std::array<double, 3> hi = wide(b.hi);
    for (std::size_t k = 0; k < 3; ++k) {
        const double a = (lo[k] - o[k]) / d[k];
        const double c = (hi[k] - o[k]) / d[k];
        t0 = std::max(t0, std::min(a, c));
        t1 = std::min(t1, std::max(a, c));
    }
    return t0 < t1;
}

// A level's depth image drawn on the CPU: the boxes' faces through sun_clip,
// the highest depth winning, sampled at texel centres.
class Map {
public:
    Map(const SunMaps& maps, int level, int size, std::span<const Box> boxes)
        : size_(size),
          depth_(static_cast<std::size_t>(size) * static_cast<std::size_t>(size), 0.0F) {
        for (const Box& b : boxes) {
            std::array<float3, 8> c{};
            for (std::size_t i = 0; i < 8; ++i) {
                c[i] = sun_clip(maps, level,
                                {(i & 1U) != 0 ? b.hi.x : b.lo.x, (i & 2U) != 0 ? b.hi.y : b.lo.y,
                                 (i & 4U) != 0 ? b.hi.z : b.lo.z});
            }
            constexpr std::array<std::array<std::size_t, 4>, 6> kFaces{{{0, 1, 3, 2},
                                                                        {4, 5, 7, 6},
                                                                        {0, 1, 5, 4},
                                                                        {2, 3, 7, 6},
                                                                        {0, 2, 6, 4},
                                                                        {1, 3, 7, 5}}};
            for (const auto& f : kFaces) {
                triangle(c[f[0]], c[f[1]], c[f[2]]);
                triangle(c[f[0]], c[f[2]], c[f[3]]);
            }
        }
    }
    [[nodiscard]] float texel(int x, int y) const {
        x = std::clamp(x, 0, size_ - 1);
        y = std::clamp(y, 0, size_ - 1);
        return depth_[index(x, y)];
    }
    // One nearest-texel comparison, as GREATER_OR_EQUAL.
    [[nodiscard]] float fetch(float2 uv, float reference) const {
        const auto s = static_cast<float>(size_);
        return reference >= texel(static_cast<int>(std::floor(uv.x * s)),
                                  static_cast<int>(std::floor(uv.y * s)))
                   ? 1.0F
                   : 0.0F;
    }

private:
    [[nodiscard]] std::size_t index(int x, int y) const {
        return static_cast<std::size_t>(y) * static_cast<std::size_t>(size_) +
               static_cast<std::size_t>(x);
    }
    void triangle(const float3& a, const float3& b, const float3& c) {
        const auto s = static_cast<float>(size_);
        const auto px = [s](const float3& p) {
            return float2{(p.x * 0.5F + 0.5F) * s, (p.y * 0.5F + 0.5F) * s};
        };
        const float2 p0 = px(a);
        const float2 p1 = px(b);
        const float2 p2 = px(c);
        const float area = (p1.x - p0.x) * (p2.y - p0.y) - (p1.y - p0.y) * (p2.x - p0.x);
        if (std::abs(area) < 1e-9F) {
            return;
        }
        const int x0 = std::max(0, static_cast<int>(std::floor(std::min({p0.x, p1.x, p2.x}))));
        const int x1 = std::min(size_ - 1, static_cast<int>(std::max({p0.x, p1.x, p2.x})));
        const int y0 = std::max(0, static_cast<int>(std::floor(std::min({p0.y, p1.y, p2.y}))));
        const int y1 = std::min(size_ - 1, static_cast<int>(std::max({p0.y, p1.y, p2.y})));
        for (int y = y0; y <= y1; ++y) {
            for (int x = x0; x <= x1; ++x) {
                const float2 q{static_cast<float>(x) + 0.5F, static_cast<float>(y) + 0.5F};
                const auto edge = [&q, area](const float2& u, const float2& v) {
                    return ((v.x - u.x) * (q.y - u.y) - (v.y - u.y) * (q.x - u.x)) / area;
                };
                const float w2 = edge(p0, p1);
                const float w0 = edge(p1, p2);
                const float w1 = edge(p2, p0);
                if (w0 >= 0.0F && w1 >= 0.0F && w2 >= 0.0F) {
                    float& d = depth_[index(x, y)];
                    d = std::max(d, w0 * a.z + w1 * b.z + w2 * c.z);
                }
            }
        }
    }
    int size_;
    std::vector<float> depth_;
};

// Houses and a few towers scattered around the eye.
std::vector<Box> boxes(std::uint64_t seed) {
    core::Pcg32 rng(seed, 1);
    std::vector<Box> out;
    for (int i = 0; i < 40; ++i) {
        const auto x = static_cast<float>(rng.next_double(-80.0, 160.0 - 80.0));
        const auto y = static_cast<float>(rng.next_double(-80.0, 160.0 - 80.0));
        const auto wx = static_cast<float>(rng.next_double(4.0, 4.0 + 12.0));
        const auto wy = static_cast<float>(rng.next_double(4.0, 4.0 + 12.0));
        const auto h = static_cast<float>(rng.next_double(3.0, 3.0 + (i % 8 == 0 ? 30.0 : 8.0)));
        out.push_back({{x, y, -3.0F}, {x + wx, y + wy, h}});
    }
    return out;
}

// The scene frame taken as ECEF with the reference eye at its origin, so
// positions from the eye are scene positions.
SceneFrame identity_frame() {
    SceneFrame f;
    f.to_ecef.r = {sim::Vec3{1.0, 0.0, 0.0}, sim::Vec3{0.0, 1.0, 0.0}, sim::Vec3{0.0, 0.0, 1.0}};
    return f;
}

}  // namespace

VIPER_TEST("sun map lookup agrees with rays cast at the sun") {
    for (const double elevation : {60.0, 30.0, 10.0}) {
        SunMapsInput in = input(elevation);
        in.size = 2048;
        in.levels = 1;
        const SunMaps maps = make_sun_maps(in);
        const std::vector<Box> scene = boxes(11);
        const Map map(maps, 0, 2048, scene);
        const SunReceiver r = make_sun_receiver(maps, identity_frame(), {}, 1.0F);
        const SunFetch fetch = [&map](int /*level*/, float2 uv, float ref) {
            return map.fetch(uv, ref);
        };
        const float3 sun = to_float(in.sun);
        core::Pcg32 rng(5, 1);
        int tested = 0;
        int wrong = 0;
        int shadowed = 0;
        const float3 up{0.0F, 0.0F, 1.0F};
        while (tested < 20000) {
            const float3 p{static_cast<float>(rng.next_double(-90.0, 180.0 - 90.0)),
                           static_cast<float>(rng.next_double(-90.0, 180.0 - 90.0)), 0.0F};
            const bool inside = std::any_of(scene.begin(), scene.end(), [&p](const Box& b) {
                return p.x > b.lo.x && p.x < b.hi.x && p.y > b.lo.y && p.y < b.hi.y;
            });
            if (inside) {
                continue;
            }
            const bool ray = std::any_of(scene.begin(), scene.end(),
                                         [&](const Box& b) { return ray_hits(b, p, in.sun); });
            // A tiny footprint: the fetches stay within a texel of the point.
            const float v =
                sun_visibility(r, p, {0.01F, 0.0F, 0.0F}, {0.0F, 0.01F, 0.0F}, up, sun, fetch);
            ++tested;
            shadowed += ray ? 1 : 0;
            wrong += (v < 0.5F) != ray ? 1 : 0;
        }
        CHECK(shadowed > 500);
        CHECK(wrong < tested / 100);  // the texels along shadow edges
    }
}

VIPER_TEST("sun map leaves ground below every caster lit") {
    const SunMapsInput in = input(45.0);  // casters from -10 m up
    const SunReceiver r = make_sun_receiver(make_sun_maps(in), identity_frame(), {}, 1.0F);
    const SunFetch empty = [](int /*level*/, float2 /*uv*/, float ref) {
        return ref >= 0.0F ? 1.0F : 0.0F;
    };
    CHECK(sun_visibility(r, {5.0F, 5.0F, -40.0F}, {0.01F, 0.0F, 0.0F}, {0.0F, 0.01F, 0.0F},
                         {0.0F, 0.0F, 1.0F}, to_float(in.sun), empty) == 1.0F);
}

VIPER_TEST("sun map snapping keeps a fixed point on its texel fraction") {
    const float3 world{123.4F, -56.7F, 8.0F};
    SunMapsInput in = input(35.0);
    const SunMaps before = make_sun_maps(in);
    in.eye = in.eye + sim::Vec3{1234.567, -987.654, 21.0};
    in.height_agl = 61.0;
    const SunMaps after = make_sun_maps(in);
    for (int level = 0; level < kSunLevels; ++level) {
        const SunLevel& l = before.levels[static_cast<std::size_t>(level)];
        const double texels = l.width / l.texel;
        const float3 a = sun_clip(before, level, world);
        const float3 b = sun_clip(after, level, world);
        const double dx = static_cast<double>(a.x - b.x) * 0.5 * texels;
        const double dy = static_cast<double>(a.y - b.y) * 0.5 * texels;
        CHECK(std::abs(dx - std::round(dx)) < 0.05);
        CHECK(std::abs(dy - std::round(dy)) < 0.05);
        CHECK(a.z == b.z);
    }
}

VIPER_TEST("sun map planes keep every caster that reaches the box") {
    for (const double elevation : {50.0, 5.0}) {
        const SunMaps maps = make_sun_maps(input(elevation));
        const CasterParams p = make_caster_params(maps, 1, false);
        core::Pcg32 rng(9, 1);
        int reaching = 0;
        int far_dropped = 0;
        for (int i = 0; i < 20000; ++i) {
            const Sphere s{{static_cast<float>(rng.next_double(-2000.0, 4000.0 - 2000.0)),
                            static_cast<float>(rng.next_double(-2000.0, 4000.0 - 2000.0)),
                            static_cast<float>(rng.next_double(0.0, 60.0))},
                           static_cast<float>(rng.next_double(1.0, 1.0 + 10.0))};
            // Points of the sphere that land inside the level's box.
            bool reaches = false;
            for (int k = 0; k < 64 && !reaches; ++k) {
                const double z = 1.0 - 2.0 * (k + 0.5) / 64.0;
                const double a = 2.399963 * k;
                const double q = std::sqrt(1.0 - z * z);
                const float3 point =
                    s.centre + float3{static_cast<float>(q * std::cos(a)),
                                      static_cast<float>(q * std::sin(a)), static_cast<float>(z)} *
                                   s.radius;
                const float3 c = sun_clip(maps, 1, point);
                reaches = std::abs(c.x) <= 1.0F && std::abs(c.y) <= 1.0F;
            }
            const bool kept = casts(p, MeshMode::Unique, s, 30.0F);
            CHECK(kept || !reaches);
            reaching += reaches ? 1 : 0;
            far_dropped += kept ? 0 : 1;
        }
        CHECK(reaching > 100);
        CHECK(far_dropped > 1000);
    }
}

VIPER_TEST("sun map drops ribbons small casters and trees beyond their levels") {
    const SunMaps maps = make_sun_maps(input(45.0));
    const Sphere at{{0.0F, 0.0F, 0.0F}, 5.0F};
    // At 45 degrees a shadow is as long as the building is high.
    const CasterParams coarse = make_caster_params(maps, 5, true);  // 8 m texels
    CHECK(!casts(coarse, MeshMode::Unique, at, 7.0F));
    CHECK(casts(coarse, MeshMode::Unique, at, 9.0F));
    for (int level = 0; level < kSunLevels; ++level) {
        const CasterParams p = make_caster_params(maps, level, true);
        CHECK(!casts(p, MeshMode::Unique, at, 0.0F));  // a ribbon
        CHECK(casts(p, MeshMode::Instanced, at, 0.0F) == (level < kSunTreeLevels));
        CHECK(!casts(make_caster_params(maps, level, false), MeshMode::Instanced, at, 0.0F));
    }
}

VIPER_TEST("sun map drops short shadows from the farthest level alone") {
    SunMapsInput in = input(45.0);
    in.far_texels = 3.0;
    const SunMaps maps = make_sun_maps(in);
    const Sphere at{{0.0F, 0.0F, 0.0F}, 5.0F};
    const CasterParams far = make_caster_params(maps, 5, false);  // 8 m texels
    CHECK(!casts(far, MeshMode::Unique, at, 23.0F));
    CHECK(casts(far, MeshMode::Unique, at, 25.0F));
    CHECK(casts(make_caster_params(maps, 4, false), MeshMode::Unique, at, 5.0F));
    // The limit is the shadow's length: with a low sun lower buildings keep theirs.
    in.sun = sun_at(10.0, 130.0);
    CHECK(casts(make_caster_params(make_sun_maps(in), 5, false), MeshMode::Unique, at, 5.0F));
}

VIPER_TEST("sun map view cull keeps every low caster whose shadow is in view") {
    const SceneFrame frame = identity_frame();
    core::Pcg32 rng(21, 1);
    int in_view = 0;
    int dropped = 0;
    for (int look = 0; look < 40; ++look) {
        // The lowest sun with full shadows, and higher ones, from any side.
        SunMapsInput in = input(rng.next_double(5.0, 60.0));
        in.sun = sun_at(rng.next_double(5.0, 60.0), rng.next_double(0.0, 360.0));
        in.eye.z = in.height_agl = rng.next_double(2.0, 1500.0);
        const SunMaps maps = make_sun_maps(in);
        const double heading = rng.next_double(0.0, 360.0) * kD2R;
        const double down = rng.next_double(-20.0, 80.0) * kD2R;
        const sim::Vec3 fwd{std::sin(heading) * std::cos(down), std::cos(heading) * std::cos(down),
                            -std::sin(down)};
        const sim::Vec3 right{std::cos(heading), -std::sin(heading), 0.0};
        const sim::Vec3 below{-std::sin(heading) * std::sin(down),
                              -std::cos(heading) * std::sin(down), -std::cos(down)};
        CullView eye;
        eye.eye = in.eye;
        eye.ecef_to_cam.r = {right, below, fwd};
        eye.fov = {1.2, 1.2, 1.2, 1.2};
        const std::array eyes{eye};
        const CullParams view = make_cull_params(eyes, frame, 0.0F, 0.0F);
        const CasterParams near_view = make_caster_params(maps, 5, false, &view);
        const CasterParams around = make_caster_params(maps, 5, false);
        for (int i = 0; i < 4000; ++i) {
            const auto h = static_cast<float>(rng.next_double(3.0, 14.9));
            const Sphere s{{static_cast<float>(rng.next_double(-7000.0, 7000.0)),
                            static_cast<float>(rng.next_double(-7000.0, 7000.0)), 0.5F * h},
                           10.0F};
            if (!casts(around, MeshMode::Unique, s, h)) {
                continue;
            }
            const float reach = h / static_cast<float>(in.sun.z);
            bool shadow_seen = false;
            for (int k = 0; k <= 16; ++k) {
                const float t = reach * static_cast<float>(k) / 16.0F;
                const float3 roof{s.centre.x, s.centre.y, h};
                shadow_seen = shadow_seen || in_frusta(view, {roof - to_float(in.sun) * t, 0.0F});
            }
            const bool kept = casts(near_view, MeshMode::Unique, s, h);
            CHECK(kept || !shadow_seen);
            CHECK(casts(near_view, MeshMode::Unique, s, 40.0F));  // a tower, wherever it is
            in_view += shadow_seen ? 1 : 0;
            dropped += kept ? 0 : 1;
        }
        // The near levels hold casters all around.
        CHECK(make_caster_params(maps, kSunViewLevel - 1, false, &view).view.eyes == 0);
    }
    CHECK(in_view > 1000);
    CHECK(dropped > 1000);
}

VIPER_TEST("sun map fades at low sun and drops fine levels high up") {
    CHECK(make_sun_maps(input(2.9)).fade == 0.0F);
    CHECK(!make_sun_maps(input(2.9)).active());
    CHECK(std::abs(make_sun_maps(input(4.0)).fade - 0.5F) < 1e-3F);
    CHECK(make_sun_maps(input(6.0)).fade == 1.0F);
    SunMapsInput in = input(45.0);
    in.height_agl = 500.0;  // above the usable radius of levels 0 (224 m) and 1 (448 m)
    CHECK(make_sun_maps(in).first == 2);
    in.height_agl = 8000.0;
    CHECK(!make_sun_maps(in).active());
    in.size = 4096;  // the same boxes, texels half the size
    in.height_agl = 0.0;
    CHECK(make_sun_maps(in).levels[0].width == 512.0);
    CHECK(make_sun_maps(in).levels[0].texel == 0.125);
}

VIPER_TEST("sun lookup picks levels by place and pixel and follows the long axis") {
    SunMapsInput in = input(45.0);
    in.height_agl = 0.0;
    in.eye = {0.0, 0.0, 0.0};
    const SunReceiver r = make_sun_receiver(make_sun_maps(in), identity_frame(), {}, 1.0F);
    const float3 small_x{0.01F, 0.0F, 0.0F};
    const float3 small_y{0.0F, 0.01F, 0.0F};
    CHECK(sun_lookup(r, {10.0F, 0.0F, 0.0F}, small_x, small_y).level == 0);
    // In the last quarter of level 0 (168 to 224 m) the next one mixes in.
    const SunLookup edge = sun_lookup(r, {196.0F, 0.0F, 0.0F}, small_x, small_y);
    CHECK(edge.level == 0 && edge.blend > 0.4F && edge.blend < 0.6F);
    CHECK(sun_lookup(r, {300.0F, 0.0F, 0.0F}, small_x, small_y).level == 1);
    CHECK(!sun_lookup(r, {8000.0F, 0.0F, 0.0F}, small_x, small_y).inside);
    CHECK(sun_lookup(r, {7000.0F, 0.0F, 0.0F}, small_x, small_y).fade_out > 0.5F);
    // A pixel 1.5 m across and 30 m along: 7.5 m texels wanted, along y.
    const SunLookup grazing =
        sun_lookup(r, {10.0F, 0.0F, 0.0F}, {1.5F, 0.0F, 0.0F}, {0.0F, 30.0F, 0.0F});
    CHECK(grazing.level >= 4);
    CHECK(std::abs(grazing.axis.y) > 0.99F);
    CHECK(std::abs(grazing.spread - 7.5F) < 0.01F);
}

VIPER_TEST("sun receiver maps positions as the casters are drawn") {
    // A frame turned and moved away from ECEF's axes, and an eye off its origin.
    const SceneFrame frame = make_frame({36.15, -115.15, 600.0});
    SunMapsInput in = input(25.0);
    const SunMaps maps = make_sun_maps(in);
    const sim::Vec3 ref = frame.origin_ecef + frame.to_ecef * in.eye;
    const SunReceiver r = make_sun_receiver(maps, frame, ref, 0.75F);
    const float3 p{40.0F, -30.0F, 12.0F};
    const float3 rel = to_float(scene_to_ecef(frame, p) - ref);
    for (int level = 0; level < kSunLevels; ++level) {
        const float4& l = r.level[static_cast<std::size_t>(level)];
        const float3 clip = sun_clip(maps, level, p);
        const float x = r.row_x.x * rel.x + r.row_x.y * rel.y + r.row_x.z * rel.z + l.x;
        const float y = r.row_y.x * rel.x + r.row_y.y * rel.y + r.row_y.z * rel.z + l.y;
        CHECK(std::abs(x - clip.x * 0.5F * l.w) < 0.01F);
        CHECK(std::abs(y - clip.y * 0.5F * l.w) < 0.01F);
        const float depth = r.row_z.x * rel.x + r.row_z.y * rel.y + r.row_z.z * rel.z + r.row_z.w;
        CHECK(std::abs(depth - clip.z) < 1e-4F);
    }
}
