// The clouds feature's pure parts (features::kClouds, DR-56): where the cloud field lies on the
// earth, what the settings mean and how large the march image is. What the field is made of is in
// clouds_field.hpp. The layer's shell and density, the light and the march, and the upsample's
// weights are in shaders/clouds_shape.h, clouds_light.h, clouds_ray.h and clouds_upsample.h, which
// the unit tests run as they are.
//
// One layer, no weather: a shell around the ellipsoid between two geodetic heights. The planet is
// the sphere the atmosphere tables use (radius frame.atmo.x, centred below the eye along the
// geodetic up), which is accurate to metres over the theatre.
#pragma once

#include <viper/render/math.hpp>
#include <viper/sim/vec.hpp>

#include <array>
#include <cstdint>
#include <optional>
#include <span>
#include <string>
#include <string_view>

namespace viper::render::clouds {

// Rays are marched no further than this.
inline constexpr double kMaxRangeM = 100000.0;

// --- Where the field lies -------------------------------------------------------------------
// The field is flat: its plane touches the ellipsoid at the anchor (over Las Vegas), x east and y
// north there. shaders/clouds_shape.h (CloudRay) says how a point of the world gets its place on
// it. All that needs doubles is the eye's own place, less a whole number of repeats.
struct FieldFrame {
    sim::Vec3 anchor;  // ECEF, on the ellipsoid
    sim::Vec3 east;
    sim::Vec3 north;
};
[[nodiscard]] const FieldFrame& field_frame() noexcept;

struct FieldEye {
    std::array<float, 2> place{};   // on the plane (m), within half a repeat of 0
    std::array<float, 2> offset{};  // from the axis through the anchor (CloudRay::offset)
};
// `up`: geodetic up at the eye, `planet_m`: the planet's radius.
[[nodiscard]] FieldEye field_eye(const sim::Vec3& eye_ecef, const sim::Vec3& up, double height_m,
                                 double planet_m) noexcept;

// Unit vector to the sun in the field, for a place where `up` is up. A sun lower than about 2
// degrees counts as that high: the light volumes are swept along it from the top.
[[nodiscard]] float3 field_sun(const sim::Vec3& to_sun, const sim::Vec3& up) noexcept;

// --- Settings -------------------------------------------------------------------------------
// From as good as the renderer can draw them to what the heaviest view has room for. All are the
// same shader with other numbers.
enum class Quality : std::uint8_t { Film, Reference, High, Target, Low };
[[nodiscard]] std::string_view quality_name(Quality q) noexcept;
[[nodiscard]] std::optional<Quality> parse_quality(std::string_view name) noexcept;

// The layered clouds beside the cumulus, from the lowest up (shaders/clouds_sheets.h).
enum class Sheet : std::uint8_t {
    Stratus,
    Stratocumulus,
    Altocumulus,
    Altostratus,
    Cirrocumulus,
    Cirrostratus,
    Cirrus
};
inline constexpr std::size_t kSheets = 7;
// How much there is of each, 0 (none) to 1.
using SheetAmounts = std::array<double, kSheets>;
[[nodiscard]] std::string_view sheet_name(Sheet s) noexcept;
[[nodiscard]] std::optional<Sheet> parse_sheet(std::string_view name) noexcept;
// ", cirrus 0.5" for each there is.
[[nodiscard]] std::string sheets_text(const SheetAmounts& amounts);
[[nodiscard]] bool any_sheet(const SheetAmounts& amounts) noexcept;
// What the sheets above a height (m) leave of the sunlight: x straight on, y scattered about, both
// over that on a level surface above them. `sun_height`: the sine of it.
[[nodiscard]] float2 light_under(const SheetAmounts& amounts, double height,
                                 double sun_height) noexcept;

// The low clouds of a sky from clear (0) to overcast (1), in one number: first the cumulus become
// more, then stratocumulus at their base closes the gaps.
struct LowClouds {
    double coverage;  // RenderSettings::clouds_coverage
    double stratocumulus;
};
[[nodiscard]] LowClouds low_clouds(double cover) noexcept;
// The number that comes closest to what there is.
[[nodiscard]] double cover_of(const LowClouds& low) noexcept;
// Height of its base above the ellipsoid, m.
[[nodiscard]] double sheet_base(Sheet s) noexcept;
// Of all layers from the lowest up, the cumulus one of them.
[[nodiscard]] double layer_base(std::size_t layer) noexcept;
// "cirrus=0.5,stratus=1": sets those in `amounts`. False, and nothing set, if it is not of that
// form.
[[nodiscard]] bool parse_sheets(std::string_view text, SheetAmounts& amounts) noexcept;

struct QualityNumbers {
    double march_scale;  // march_extent, march_extent_by_angle
    float step;          // the rest: CloudQuality (shaders/clouds_ray.h)
    float growth;
    int sun_samples;
    float sun_reach;
    int detail;
    int sun_detail;
    float calm;
    float sharpen;  // of the upsample (cubic_weights, shaders/clouds_upsample.h), 0: a plain blend
    std::uint32_t steps;  // the most places a ray looks at (effective_steps)
    // The same up to where the far view begins (RenderSettings::clouds_far_view), 0: without one.
    std::uint32_t near_steps;
    // How fine the far view is, over the pixels in the middle of the eye's image, along each axis.
    float far_scale = 1.0F;
};
[[nodiscard]] QualityNumbers quality_numbers(Quality q) noexcept;
// CloudLight::glow_fade for how deep light soaks into the clouds, 0..1.
[[nodiscard]] float glow_fade(double scatter) noexcept;

// The march scale asked for, or the quality's own for 0.
[[nodiscard]] double effective_scale(double requested, Quality q) noexcept;

// The most places a ray looks at along its way (not counting those towards the sun), or the
// quality's own for 0. A ray that runs short takes longer steps, so it always gets to its end
// (cloud_pace, shaders/clouds_ray.h). A few rays along the horizon need the most, and the GPU's
// time hangs on them: this limit is the first thing to turn.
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

}  // namespace viper::render::clouds
