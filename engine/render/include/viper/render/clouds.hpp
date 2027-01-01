// The clouds feature's pure parts (features::kClouds, DR-56): where the cloud field lies on the
// earth, what the settings mean and how large the march image is. What a sky is made of is in
// clouds_weather.hpp. The clouds' layer, the pace of a ray and the upsample's weights are in
// shaders/clouds_ray.h and clouds_upsample.h, which the unit tests run as they are.
//
// The clouds lie in a shell around the ellipsoid between two geodetic heights. The planet is the
// sphere the atmosphere tables use (radius frame.atmo.x, centred below the eye along the geodetic
// up), which is accurate to metres over the theatre.
#pragma once

#include <viper/render/math.hpp>
#include <viper/sim/vec.hpp>

#include <array>
#include <cstdint>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace viper::render::clouds {

// --- Where the field lies -------------------------------------------------------------------
// The field is flat: its plane touches the ellipsoid at the anchor (over Las Vegas), x east and y
// north there. shaders/clouds_ray.h (CloudRay) says how a point of the world gets its place on
// it. All that needs doubles is the eye's own place, less a whole number of repeats.
struct FieldFrame {
    sim::Vec3 anchor;  // ECEF, on the ellipsoid
    sim::Vec3 east;
    sim::Vec3 north;
};
[[nodiscard]] const FieldFrame& field_frame() noexcept;

struct FieldEye {
    std::array<float, 2> place{};   // on the plane (m), within half of `repeat` of 0
    std::array<float, 2> offset{};  // from the axis through the anchor (CloudRay::offset)
};
// `up`: geodetic up at the eye, `planet_m`: the planet's radius, `repeat`: after how many metres
// all there is on the plane repeats, `drift`: how far the wind has carried the clouds over it, east
// and north (m).
[[nodiscard]] FieldEye field_eye(const sim::Vec3& eye_ecef, const sim::Vec3& up, double height_m,
                                 double planet_m, double repeat,
                                 const std::array<double, 2>& drift = {}) noexcept;

// Where a place on the plane is (m, as FieldEye::place, but not less any repeats): latitude and
// longitude in degrees.
[[nodiscard]] std::array<double, 2> degrees_at(double x, double y) noexcept;
// And the other way round.
[[nodiscard]] std::array<double, 2> plane_at(double latitude, double longitude) noexcept;

// Unit vector to the sun in the field, for a place where `up` is up. A sun lower than about 2
// degrees counts as that high: the light volumes are swept along it from the top.
[[nodiscard]] float3 field_sun(const sim::Vec3& to_sun, const sim::Vec3& up) noexcept;

// --- Settings -------------------------------------------------------------------------------
// From as good as the renderer can draw them to what the heaviest view has room for. All are the
// same shader with other numbers.
enum class Quality : std::uint8_t { Film, Reference, High, Target, Low };
[[nodiscard]] std::string_view quality_name(Quality q) noexcept;
[[nodiscard]] std::optional<Quality> parse_quality(std::string_view name) noexcept;

struct QualityNumbers {
    double march_scale;  // march_extent, march_extent_by_angle
    float sharpen;  // of the upsample (cubic_weights, shaders/clouds_upsample.h), 0: a plain blend
    std::uint32_t steps;  // the most places a ray looks at (effective_steps)
    // The same up to where the far view begins (RenderSettings::clouds_far_view), 0: without one.
    std::uint32_t near_steps;
    // How fine the far view is, over the pixels in the middle of the eye's image, along each axis.
    float far_scale = 1.0F;
    // How fine a headset's image of the clouds in front of the shared ones is, over the march
    // scale: the closer a cloud, the more pixels its smallest eddies cover anyway.
    float close_scale = 1.0F;
    // The most places a ray of the far view looks at. Its time hangs on the few rays at the horizon
    // that need them all, one after the other.
    std::uint32_t far_steps = 512;
};
[[nodiscard]] QualityNumbers quality_numbers(Quality q) noexcept;
// The march scale asked for, or the quality's own for 0.
[[nodiscard]] double effective_scale(double requested, Quality q) noexcept;

// The most places a ray looks at along its way or the quality's own for 0, where a piece with four
// looks at the smallest eddies counts as one (shaders/clouds_weather_march.glsl). A ray that runs
// short takes longer steps, so it always gets to its end (cloud_pace, shaders/clouds_ray.h). A few
// rays along the horizon need the most, and the GPU's time hangs on them: this limit is the first
// thing to turn.
inline constexpr std::uint32_t kMostSteps = 1024;
[[nodiscard]] std::uint32_t effective_steps(std::uint32_t requested, Quality q) noexcept;

// March image size for a scene target size and a march scale (0..1), at least 1 x 1.
struct Extent2 {
    std::uint32_t width = 1;
    std::uint32_t height = 1;
    friend bool operator==(const Extent2&, const Extent2&) = default;
};
[[nodiscard]] Extent2 march_extent(Extent2 target, double scale) noexcept;

// In a view with several cameras (a headset) the march scale is a resolution by angle,
// not a fraction of the eye image, which is finer than the flat screen needs: a march
// pixel covers what it covers at the same scale on a 1080p screen with a 60 degree
// vertical field of view (about 9 per degree at 0.5). This is that screen's pixel
// (tangent units, 2 tan 30 / 1080).
inline constexpr double kReferencePixelTan = 1.069167e-3;
// March image size for eyes of these fields of view, even in angle (march_to_ndc,
// shaders/clouds_upsample.h). One image holds them all, so the widest eye sets each axis. Kept
// between a quarter of the target (below that the depth footprint scan misses pixels) and the
// target's own size.
[[nodiscard]] Extent2 march_extent_by_angle(Extent2 target, std::span<const Fov> eyes,
                                            double scale) noexcept;

// How bright the weather's clouds are drawn, chosen by eye. Closed low or middle cloud stays as it
// is: rain is dark. 1, 0 and 1: as their light is worked out.
struct Look {
    float bright = 1.1F;  // all of a cloud
    float shade = 0.3F;   // 0..1: how much of its shaded side is lifted towards the sunlit one
    float relief = 0.5F;  // how much brighter small heads are where they face the sun
};

// What the rays of one march did in a frame (src/clouds_rays.hpp).
struct RayCounts {
    struct Looks {
        double each = 0.0;  // of a ray that looks for cloud at all, on average
        double busy = 0.0;  // the share of the card's work for these that a ray needed, 0..1: rays
                            // run in groups, and all wait for the one that needs it
        double runs = 0.0;  // how often a group did it, in millions
    };
    std::string_view march;  // "near", "shared" or "far"
    std::uint32_t rays = 0;
    std::uint32_t looking = 0;
    Looks air;    // looks for the next cloud
    Looks cloud;  // steps through one
    Looks light;  // looks at the light there
    std::uint32_t median =
        0;                   // looks in air and steps in cloud of a ray: half have fewer than this,
    std::uint32_t most = 0;  // and 99 of 100 than this
};
// From what the shaders have counted (VIPER_RAYS_TOTALS). Marches without rays are left out.
[[nodiscard]] std::vector<RayCounts> ray_counts(std::span<const std::uint32_t> totals);
[[nodiscard]] std::string ray_text(const RayCounts& c);

// One picture for all eyes of a headset (shaders/clouds_shared.frag): axes between theirs, ECEF ->
// x right, y down, z forward, and all that any of them sees.
struct SharedView {
    Mat3d axes;
    Fov fov;
};
[[nodiscard]] SharedView shared_view(std::span<const Mat3d> ecef_to_eyes,
                                     std::span<const Fov> fovs) noexcept;
// Its size, even in angle and as fine as march images of `march` pixels for these eyes.
[[nodiscard]] Extent2 shared_extent(Extent2 march, std::span<const Fov> fovs,
                                    const Fov& shared) noexcept;

}  // namespace viper::render::clouds
