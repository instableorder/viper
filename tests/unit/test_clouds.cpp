// The clouds feature: where the field lies on the earth and what the settings mean (clouds.hpp),
// and what the shaders compute themselves: the layer and the pace of a ray (clouds_ray.h) and the
// upsample's weights (clouds_upsample.h). No GPU.
#include "test_harness.hpp"

#include <viper/render/clouds.hpp>
#include <viper/sim/geo.hpp>

#include <algorithm>
#include <array>
#include <clouds_ray.h>
#include <clouds_upsample.h>
#include <cmath>
#include <cstdint>
#include <shared.h>
#include <span>
#include <tuple>
#include <utility>
#include <vector>

using namespace viper;
using namespace viper::render::clouds;
namespace gpu = viper::render::gpu;

namespace {

constexpr double kPlanet = 6360000.0;
constexpr double kPi = 3.14159265358979;
constexpr double kRad = kPi / 180.0;
// A layer of clouds (m).
constexpr double kBaseM = 2000.0;
constexpr double kTopM = 3100.0;

struct Interval {
    double enter, exit;
};

bool near(double a, double b, double eps) {
    return std::abs(a - b) <= eps;
}

// Distance to a sphere of `height` above the planet from an eye at `eye_h`,
// along a ray with up-cosine mu: the exact far root, to compare with.
double far_root(double eye_h, double mu, double height) {
    const double c = kPlanet + eye_h;
    const double r = kPlanet + height;
    return -c * mu + std::sqrt(c * c * mu * mu - c * c + r * r);
}

// The shader's shell for the layer, in its floats.
Interval shell(double eye_h, double mu) {
    const gpu::vec2 piece = gpu::shell_first_piece(
        static_cast<float>(kPlanet), static_cast<float>(eye_h), static_cast<float>(mu),
        static_cast<float>(kBaseM), static_cast<float>(kTopM));
    return {static_cast<double>(piece.x), static_cast<double>(piece.y)};
}

// Height above the planet at distance t along the ray.
double height_along(double eye_h, double mu, double t) {
    const double c = kPlanet + eye_h;
    return std::sqrt(c * c + 2.0 * c * mu * t + t * t) - kPlanet;
}

// A ray as the march shader sets it up, for an eye anywhere.
gpu::CloudRay ray_from(const sim::Vec3& eye, const sim::Vec3& dir) {
    const sim::geo::Geodetic geo = sim::geo::to_geodetic(eye);
    const sim::Vec3 up = -sim::geo::ned_frame(geo.latitude, geo.longitude).down;
    const double height = geo.height.si();
    const FieldEye e = field_eye(eye, up, height, kPlanet, static_cast<double>(VIPER_CLOUDS_MAP_M));
    gpu::CloudRay ray{};
    ray.eye = {e.place[0], e.place[1], static_cast<float>(height)};
    ray.offset = {e.offset[0], e.offset[1]};
    ray.along = {static_cast<float>(sim::dot(dir, field_frame().east)),
                 static_cast<float>(sim::dot(dir, field_frame().north))};
    ray.climb = static_cast<float>(sim::dot(dir, up));
    ray.centre = static_cast<float>(kPlanet + height);
    ray.curve = 1.0F / ray.centre;
    ray.spread = 0.002F;
    return ray;
}

constexpr std::array<Quality, 5> kQualities{Quality::Film, Quality::Reference, Quality::High,
                                            Quality::Target, Quality::Low};

}  // namespace

// --- Where the field lies -------------------------------------------------------------------

VIPER_TEST("clouds: a place in the world has one place in the field, whatever eye looks at it") {
    constexpr auto repeat = static_cast<double>(VIPER_CLOUDS_MAP_M);
    const auto apart = [](float a, float b) {
        const double d = static_cast<double>(a) - static_cast<double>(b);
        return std::abs(d - repeat * std::round(d / repeat));
    };
    // Over the anchor, where the field repeats (72,750 m east of it the eye's place jumps), and
    // 700 km away.
    for (const auto& [lat, lon] :
         {std::pair{36.12, -115.18}, std::pair{36.12, -114.8277}, std::pair{41.0, -121.0}}) {
        const sim::geo::Geodetic at{sim::degrees(lat), sim::degrees(lon), sim::metres(2600.0)};
        const sim::Vec3 eye = sim::geo::to_ecef(at);
        const sim::geo::NedFrame ned = sim::geo::ned_frame(at.latitude, at.longitude);
        // The other eye, the next frame, and a kilometre on.
        for (const double moved : {0.064, 2.67, 1000.0}) {
            const sim::Vec3 other = eye + ned.east * moved + ned.north * (0.3 * moved);
            for (int i = 0; i < 200; ++i) {
                const double azimuth = 0.7 * i;
                const double away = 50.0 + 200.0 * i;
                const sim::Vec3 world = eye + ned.north * (std::cos(azimuth) * away) +
                                        ned.east * (std::sin(azimuth) * away) +
                                        ned.down * (away * away / (2.0 * kPlanet) - 3.0 * i);
                const auto seen_from = [&world](const sim::Vec3& from) {
                    const double t = std::sqrt(sim::dot(world - from, world - from));
                    return gpu::cloud_ray_at(ray_from(from, sim::normalized(world - from)),
                                             static_cast<float>(t));
                };
                const gpu::vec3 a = seen_from(eye);
                const gpu::vec3 b = seen_from(other);
                // The planet's sphere is laid under each eye, so the height of a far place differs
                // a little: by 0.03 mm for each metre the eye moves, at 40 km.
                const double most = 0.03 + moved * 6e-5 * (away / 40000.0);
                CHECK(apart(a.x, b.x) < most);
                CHECK(apart(a.y, b.y) < most);
                CHECK(near(static_cast<double>(a.z), static_cast<double>(b.z), most));
            }
        }
    }
}

VIPER_TEST("clouds: clouds stand upright and keep their size far from the anchor") {
    for (const auto& [lat, lon, squeezed] :
         {std::tuple{36.12, -115.18, 1e-5}, std::tuple{37.5, -113.0, 2e-3},
          std::tuple{41.0, -121.0, 8e-3}}) {
        const auto place = [](double latitude, double longitude, double height) {
            const sim::Vec3 eye = sim::geo::to_ecef(
                {sim::degrees(latitude), sim::degrees(longitude), sim::metres(height)});
            return gpu::cloud_ray_at(ray_from(eye, {0.0, 0.0, 1.0}), 0.0F);
        };
        const gpu::vec3 base = place(lat, lon, kBaseM);
        const gpu::vec3 top = place(lat, lon, kTopM);
        CHECK(near(static_cast<double>(base.x), static_cast<double>(top.x), 0.5));
        CHECK(near(static_cast<double>(base.y), static_cast<double>(top.y), 0.5));
        CHECK(near(static_cast<double>(top.z - base.z), kTopM - kBaseM, 0.01));
        // About 100 m north, on the ground: 111.0 km a degree here.
        const gpu::vec3 north = place(lat + 0.0009, lon, 0.0);
        const gpu::vec3 here = place(lat, lon, 0.0);
        const sim::Vec3 a = sim::geo::to_ecef({sim::degrees(lat), sim::degrees(lon), {}});
        const sim::Vec3 b = sim::geo::to_ecef({sim::degrees(lat + 0.0009), sim::degrees(lon), {}});
        const double real = std::sqrt(sim::dot(b - a, b - a));
        const double drawn = std::hypot(static_cast<double>(north.x - here.x),
                                        static_cast<double>(north.y - here.y));
        CHECK(near(drawn / real, 1.0, squeezed + 5e-4));
    }
}

VIPER_TEST("clouds: a place on a ray is right to centimetres as far as clouds reach") {
    // The shader takes the first terms of a series: next to the roots it stands for.
    for (const double height : {600.0, 4500.0, 12000.0}) {
        for (const double climb : {-0.9, -0.2, -0.03, -0.001, 0.0, 0.004, 0.05, 0.6}) {
            gpu::CloudRay ray{};
            ray.eye = {0.0F, 0.0F, static_cast<float>(height)};
            ray.offset = {400000.0F, 0.0F};
            ray.climb = static_cast<float>(climb);
            ray.centre = static_cast<float>(kPlanet + height);
            ray.curve = 1.0F / ray.centre;
            for (const double t : {3.0, 400.0, 3500.0, 40000.0, 260000.0}) {
                const double c = kPlanet + height;
                const double mu = static_cast<double>(ray.climb);
                const double radius = std::sqrt(c * c + t * (2.0 * c * mu + t));
                const double up = radius - kPlanet;
                if (up < 0.0 || up > 15000.0) {
                    continue;
                }
                const gpu::vec3 at = gpu::cloud_ray_at(ray, static_cast<float>(t));
                CHECK(near(static_cast<double>(at.z), up, 0.02 + 2e-7 * t));
                CHECK(near(static_cast<double>(at.x), -up / radius * 400000.0, 0.05));
            }
        }
    }
}

VIPER_TEST("clouds: the sun in the field is where it is over the eye, never on the horizon") {
    const sim::geo::Geodetic at{sim::degrees(37.0), sim::degrees(-114.0), sim::metres(0.0)};
    const sim::geo::NedFrame ned = sim::geo::ned_frame(at.latitude, at.longitude);
    for (const double height : {60.0, 10.0, 3.0, 0.0, -5.0}) {
        const sim::Vec3 sun = ned.north * (std::cos(1.0) * std::cos(height * kRad)) +
                              ned.east * (std::sin(1.0) * std::cos(height * kRad)) -
                              ned.down * std::sin(height * kRad);
        const render::float3 f = field_sun(sun, -ned.down);
        CHECK(near(static_cast<double>(dot(f, f)), 1.0, 1e-5));
        CHECK(near(static_cast<double>(f.z), std::max(std::sin(height * kRad), 0.035), 1e-6));
        CHECK(near(std::atan2(static_cast<double>(f.x), static_cast<double>(f.y)), 1.0, 0.03));
    }
    const render::float3 overhead = field_sun(-ned.down, -ned.down);
    CHECK(near(static_cast<double>(overhead.z), 1.0, 1e-6));
}

// --- A ray in the layer ---------------------------------------------------------------------

VIPER_TEST("clouds: the shell is a height band around the planet, not a plane") {
    constexpr double top = kTopM;
    // Under the deck, straight up: in at the base, out at the top.
    Interval h = shell(600.0, 1.0);
    CHECK(near(h.enter, 1400.0, 0.5) && near(h.exit, 2500.0, 0.5));
    // Inside it, straight up and straight down.
    h = shell(2500.0, 1.0);
    CHECK(near(h.enter, 0.0, 0.0) && near(h.exit, 600.0, 0.5));
    h = shell(2500.0, -1.0);
    CHECK(near(h.enter, 0.0, 0.0) && near(h.exit, 500.0, 0.5));
    // Above it, looking down: in at the top, out at the base.
    h = shell(5000.0, -1.0);
    CHECK(near(h.enter, 1900.0, 0.5) && near(h.exit, 3000.0, 0.5));
    // Never inside: above it and looking up or level.
    CHECK(!(shell(5000.0, 1.0).exit > shell(5000.0, 1.0).enter));
    CHECK(!(shell(5000.0, 0.0).exit > shell(5000.0, 0.0).enter));
    // From inside, a level ray leaves through the top at the distance the curvature
    // gives, not never; from under the deck it reaches the base the same way.
    h = shell(2500.0, 0.0);
    CHECK(near(h.exit, far_root(2500.0, 0.0, top), 1.0));
    CHECK(h.exit > 80000.0 && h.exit < 95000.0);
    CHECK(near(shell(600.0, 0.0).enter, far_root(600.0, 0.0, kBaseM), 1.0));
}

VIPER_TEST("clouds: the march starts where the ray enters the layer and stays in it") {
    constexpr double top = kTopM;
    constexpr double kMaxRangeM = 100000.0;
    constexpr double tolerance = 2.0;  // m, the shader's floats
    const auto inside = [&](double height, double slack) {
        return height > kBaseM - slack && height < top + slack;
    };
    int marched = 0;
    for (const double eye :
         {100.0, 760.0, 1830.0, 1990.0, 2010.0, 2750.0, 3490.0, 3510.0, 9000.0}) {
        for (int half_degrees = -120; half_degrees <= 120; ++half_degrees) {
            const double mu = std::sin(half_degrees * 3.14159265358979 / 360.0);
            const Interval h = shell(eye, mu);
            if (h.exit <= h.enter || h.enter > kMaxRangeM) {
                // Nothing to march: right only if the ray meets no layer within range.
                for (int i = 0; i < 200; ++i) {
                    CHECK(!inside(height_along(eye, mu, kMaxRangeM * i / 200.0), -tolerance));
                }
                continue;
            }
            ++marched;
            for (int i = 0; i <= 24; ++i) {
                const double t = h.enter + (h.exit - h.enter) * i / 24.0;
                CHECK(inside(height_along(eye, mu, t), tolerance));
            }
            // It ends where the ray leaves the layer, and starts there or at the eye.
            CHECK(!inside(height_along(eye, mu, h.exit + 200.0), -tolerance) ||
                  h.exit > kMaxRangeM);
            CHECK(near(h.enter, 0.0, 0.0) ||
                  !inside(height_along(eye, mu, h.enter - 1.0), -tolerance));
        }
    }
    CHECK(marched > 500);
}

VIPER_TEST("clouds: a ray gets to its end however few looks it has") {
    for (const int samples : {8, 64, 96, 128, 256}) {
        for (const float start : {0.0F, 300.0F, 20000.0F}) {
            for (const float end : {start + 50.0F, start + 4000.0F, 100000.0F}) {
                // Every third look is one that brings it no further.
                float t = start;
                for (int left = samples; left > 0; --left) {
                    t += left % 3 == 2 ? 0.0F
                                       : gpu::cloud_pace(t, end, static_cast<float>(left),
                                                         static_cast<float>(samples));
                }
                CHECK(t > end - 0.01F * end);
            }
        }
    }
    // With looks to spare it does not hurry: near clouds are looked at closely.
    CHECK(gpu::cloud_pace(1500.0F, 100000.0F, 120.0F, 128.0F) < 25.0F);
}

// --- The upsample and the settings ----------------------------------------------------------

VIPER_TEST("clouds: a pixel beside a ridge or the cockpit takes the cloud its own depth sees") {
    using gpu::near_march_weight;
    using gpu::wide_march_weight;
    constexpr float sky = 1.0e7F;
    constexpr float ridge = 6000.0F;
    constexpr float cockpit = 0.8F;
    const auto none_of_four_fits = [](float stopped, float here) {
        return near_march_weight(1.0F, stopped, here) < gpu::MARCH_NONE_FITS;
    };
    // The march pixel holding a pixel has a bilinear weight of at least a quarter.
    for (const float here : {cockpit, 300.0F, ridge, 40000.0F, sky}) {
        CHECK(near_march_weight(0.25F, here, here) > gpu::MARCH_NONE_FITS);
    }
    for (const auto& [here, edge] : {std::pair{sky, ridge}, std::pair{sky, cockpit},
                                     std::pair{ridge, cockpit}, std::pair{40000.0F, ridge}}) {
        CHECK(none_of_four_fits(edge, here));
        // One further out that fits outweighs all fifteen others together.
        CHECK(wide_march_weight(2.0F, 2.0F, here, here) >
              3.0F * 15.0F * wide_march_weight(0.5F, 0.5F, edge, here));
        // Without one, what is in front of the edge is in front of the pixel too.
        CHECK(wide_march_weight(0.5F, 0.5F, edge, here) > 0.0F);
        // The other way round the march saw past the pixel: never.
        CHECK(none_of_four_fits(here, edge));
        CHECK(near(static_cast<double>(wide_march_weight(0.0F, 0.0F, here, edge)), 0.0, 0.0));
    }
}

VIPER_TEST("clouds: the settings go from dear to cheap, and their names give them back") {
    double rays = 1.0;
    std::uint32_t steps = kMostSteps + 1;
    for (const Quality q : kQualities) {
        CHECK(parse_quality(quality_name(q)) == q);
        const QualityNumbers n = quality_numbers(q);
        CHECK(n.march_scale <= rays && n.march_scale >= 0.25);
        rays = n.march_scale;
        // The GPU's time hangs on the longest rays: none of the settings to fly with has more.
        const bool to_fly_with = q != Quality::Film && q != Quality::Reference;
        CHECK(n.steps <= steps && (n.steps <= 200 || !to_fly_with));
        CHECK(n.near_steps <= n.steps);
        steps = n.steps;
        CHECK(effective_steps(0, q) == n.steps && effective_steps(300, q) == 300);
        CHECK(near(effective_scale(0.0, q), n.march_scale, 0.0));
        CHECK(near(effective_scale(0.3, q), 0.3, 0.0));
    }
    CHECK(!parse_quality("crude") && !parse_quality(""));
    CHECK(effective_steps(1, Quality::Low) == 4);
    CHECK(effective_steps(5000, Quality::Low) == kMostSteps);
}

VIPER_TEST("clouds: what the shaders count of their rays") {
    std::array<std::uint32_t, std::size_t{VIPER_RAYS_MARCHES} * VIPER_RAYS_TOTALS> totals{};
    // The far march: 1,000 rays, 200 look for cloud, in groups of 32.
    const std::span<std::uint32_t> far =
        std::span{totals}.subspan(std::size_t{2} * VIPER_RAYS_TOTALS);
    far[0] = 1000;
    far[1] = 200;
    far[2] = 3200;      // looks in air,
    far[5] = 16 * 200;  // which the groups did 200 times: half of their rays needed them
    far[3] = 640;
    far[6] = 16 * 20;  // all did
    far[8] = 32;
    far[VIPER_RAYS_BINS_AT] = 150;
    far[VIPER_RAYS_BINS_AT + 5] = 50;
    const std::vector<RayCounts> all = ray_counts(totals);
    CHECK(all.size() == 1);
    const RayCounts& c = all.front();
    CHECK(c.march == "far" && c.rays == 1000 && c.looking == 200);
    CHECK(std::abs(c.air.each - 16.0) < 1e-9);
    CHECK(std::abs(c.air.busy - 0.5) < 1e-9);
    CHECK(std::abs(c.cloud.busy - 1.0) < 1e-9);
    CHECK(c.light.each == 0.0 && c.light.busy == 0.0);
    CHECK(c.median == VIPER_RAYS_BIN && c.most == 6 * VIPER_RAYS_BIN);
}

VIPER_TEST("clouds: the march image is the target scaled, never empty") {
    CHECK((march_extent({1920, 1080}, 0.5) == Extent2{960, 540}));
    CHECK((march_extent({1920, 1080}, 1.0) == Extent2{1920, 1080}));
    CHECK((march_extent({1920, 1080}, 4.0) == Extent2{1920, 1080}));
    CHECK((march_extent({3, 3}, 0.05) == Extent2{1, 1}));
}

VIPER_TEST("clouds: in a headset the march is sized by angle, not by the eye image") {
    // A square eye of 100 degrees across, 1.744 radians.
    const std::array<render::Fov, 2> eyes{render::Fov{1.19, 1.19, 1.19, 1.19},
                                          render::Fov{1.19, 1.19, 1.19, 1.19}};
    // 1.744 * 0.5 / 1.069167e-3 = 816 march pixels at scale 0.5, whatever the eye image is.
    CHECK((march_extent_by_angle({2560, 2560}, eyes, 0.5) == Extent2{816, 816}));
    CHECK((march_extent_by_angle({3200, 3200}, eyes, 0.5) == Extent2{816, 816}));
    CHECK((march_extent_by_angle({3200, 3200}, eyes, 1.0) == Extent2{1631, 1631}));
    // Never finer than the eye image, never coarser than a quarter of it.
    CHECK((march_extent_by_angle({800, 800}, eyes, 0.5) == Extent2{800, 800}));
    CHECK((march_extent_by_angle({8000, 8000}, eyes, 0.5) == Extent2{2000, 2000}));
    // The widest eye along each axis sets the one image: atan 1 + atan 1.4 across.
    const std::array<render::Fov, 2> uneven{render::Fov{1.0, 1.0, 1.0, 1.0},
                                            render::Fov{1.0, 1.4, 1.0, 1.0}};
    CHECK((march_extent_by_angle({2400, 2400}, uneven, 0.5) == Extent2{812, 735}));
}

VIPER_TEST("clouds: the picture both eyes share holds all that either sees, and no more") {
    // Each eye looks 5 degrees outwards and sees farther to its own side, as in a headset.
    const auto turned = [](double deg) {
        const double c = std::cos(deg * kRad);
        const double s = std::sin(deg * kRad);
        return render::Mat3d{
            {sim::Vec3{c, 0.0, -s}, sim::Vec3{0.0, 1.0, 0.0}, sim::Vec3{s, 0.0, c}}};
    };
    const std::array<render::Mat3d, 2> to_eyes{turned(-5.0), turned(5.0)};
    const std::array<render::Fov, 2> fovs{render::Fov{1.3, 0.9, 1.1, 1.2},
                                          render::Fov{0.9, 1.3, 1.1, 1.2}};
    const SharedView all = shared_view(to_eyes, fovs);
    // Between the two.
    CHECK(near(all.axes.r[2].z, 1.0, 1e-9));
    CHECK(near(all.axes.r[0].x, 1.0, 1e-9));
    CHECK(near(all.fov.left, all.fov.right, 1e-9));
    CHECK(near(all.fov.right, std::tan(std::atan(1.3) + 5.0 * kRad), 1e-9));
    // Every direction an eye sees is in it.
    double widest = 0.0;
    double lowest = 0.0;
    for (std::size_t eye = 0; eye < 2; ++eye) {
        for (int i = 0; i <= 20; ++i) {
            for (int j = 0; j <= 20; ++j) {
                const double x = std::lerp(-fovs[eye].left, fovs[eye].right, i / 20.0);
                const double y = std::lerp(-fovs[eye].up, fovs[eye].down, j / 20.0);
                const sim::Vec3 d = all.axes * (to_eyes[eye].transposed() * sim::Vec3{x, y, 1.0});
                CHECK(d.z > 0.0);
                widest = std::max(widest, d.x / d.z);
                lowest = std::max(lowest, d.y / d.z);
            }
        }
    }
    CHECK(near(widest, all.fov.right, 1e-9));
    CHECK(near(lowest, all.fov.down, 1e-9));
    // As fine as the eyes' own images, so wider by as much as it holds more.
    const Extent2 size = shared_extent({1000, 1000}, fovs, all.fov);
    const double wider = 2.0 * std::atan(all.fov.right) / (std::atan(1.3) + std::atan(0.9));
    CHECK(near(size.width, 1000.0 * wider, 1.0));
    CHECK(size.height >= 1000);
    // One eye shares with nobody: its own view.
    const SharedView own = shared_view(std::span{to_eyes}.first(1), std::span{fovs}.first(1));
    CHECK(near(own.fov.left, 1.3, 1e-9) && near(own.fov.right, 0.9, 1e-9));
    CHECK((shared_extent({1000, 900}, std::span{fovs}.first(1), own.fov) == Extent2{1000, 900}));
}
