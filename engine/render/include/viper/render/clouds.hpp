// The clouds feature's pure parts (features::kClouds, DR-56): the world-anchored
// dither and noise coordinates, the baked noise volume and what the settings mean.
// The dither and the noise coordinates have counterparts in shaders/clouds.glsl
// that do the same arithmetic; the unit tests pin this side down. The layer's
// shell and density, the light and the march, and the upsample's weights are in
// shaders/clouds_shape.h, clouds_ray.h and clouds_upsample.h, which the tests
// run as they are.
//
// One hand-set layer, no weather: a shell around the ellipsoid between two
// geodetic heights. The planet is the sphere the atmosphere tables use (radius
// frame.atmo.x, centred below the eye along the geodetic up), which is accurate
// to metres over the theatre.
#pragma once

#include <viper/render/math.hpp>
#include <viper/sim/vec.hpp>

#include <array>
#include <cstdint>
#include <optional>
#include <span>
#include <string_view>
#include <vector>

namespace viper::render::clouds {

// The layer (m above the ellipsoid; Las Vegas is near 600 m and the Spring
// Mountains reach 3,600 m, so the deck cuts terrain on purpose).
inline constexpr double kBaseHeightM = 2000.0;
inline constexpr double kThicknessM = 1500.0;
// Rays are marched no further than this.
inline constexpr double kMaxRangeM = 100000.0;

// The noise volume: one tile of this many metres across, repeating, anchored
// to the ECEF axes (never to the camera).
inline constexpr std::uint32_t kNoiseSize = 64;
inline constexpr double kNoiseTileM = 12000.0;
inline constexpr std::uint32_t kNoiseSeed = 0x5eed'c10dU;

// --- The world-anchored dither ------------------------------------------------------------
// A fixed pattern in the world, a hash of the integer ECEF metre cell (position
// shifted right by `shift`, so cells are 2^shift m wide) with no knowledge of the
// camera or the frame: the same cell is the same value from anywhere, and a moving
// eye makes the pattern slide with the world rather than swim on the screen.
// Integer arithmetic only (the shader's pcg3d hash, bit for bit); 24 bits of
// mantissa, so the value is exact in float.
[[nodiscard]] std::uint32_t hash_cell(std::int32_t x, std::int32_t y, std::int32_t z) noexcept;
[[nodiscard]] float dither_at(const std::array<std::int32_t, 3>& world_m,
                              std::uint32_t shift) noexcept;
// Cell width for a ray whose first sample is `distance_m` away, from the angle
// one march pixel covers: about one pixel of the layer, so neighbouring pixels
// differ. A power of two between 1 m and 256 m, as a shift.
[[nodiscard]] std::uint32_t dither_shift(double distance_m, double pixel_angle) noexcept;

// What the shader gets of the eye: its integer metre and the remainder, so a
// sample `rel` metres from the eye is in the world cell
// floor(rel + remainder) + metre. The integer metre is exact; the float
// remainder is rounded (under 1e-7 m, since ECEF stays under 2^23 m).
struct EyeCell {
    std::array<std::int32_t, 3> metre{};
    std::array<float, 3> remainder{};
};
[[nodiscard]] EyeCell eye_cell(const sim::Vec3& eye_ecef) noexcept;
// The dither at a sample `rel` metres (camera-relative, float as on the GPU) from the eye.
[[nodiscard]] float dither_for_sample(const EyeCell& eye, const std::array<float, 3>& rel,
                                      std::uint32_t shift) noexcept;

// --- Noise coordinates --------------------------------------------------------------------
// The eye's position in noise tiles, modulo eight tiles: a sample `rel` metres
// away reads the volume at origin + rel / kNoiseTileM (repeat addressing). Eight,
// not one, because the shader reads the weather field at q * 0.125 — a one-tile
// wrap would shift it by 1/8 of its period. The integer metre is reduced in
// integers, so the result is good to a centimetre in float.
[[nodiscard]] std::array<float, 3> noise_origin(const EyeCell& eye) noexcept;

// --- The noise volume ---------------------------------------------------------------------
// size^3 RGBA8, x fastest, tiling in all three axes; deterministic for a seed.
//   r  Perlin-Worley: the cloud's body
//   g  Worley, 4 / 8 / 16 cells per tile: lumps
//   b  Worley, 8 / 16 / 32 cells: billows
//   a  Worley, 16 / 32 cells: wisps (erosion)
// Worley channels are inverted: 1 at a feature point.
[[nodiscard]] std::vector<std::uint8_t> bake_noise(std::uint32_t size, std::uint32_t seed);

// The cloud's edges: crude has the smooth body noise alone, target adds wisps and billows, one
// more texture read per sample in cloud. Light and steps are the same in both.
enum class Quality : std::uint8_t { Crude, Target };
[[nodiscard]] std::string_view quality_name(Quality q) noexcept;
[[nodiscard]] std::optional<Quality> parse_quality(std::string_view name) noexcept;
// The most densities a ray reads along its way (not counting those towards the sun). The march
// chooses its steps by what it meets and most rays need far fewer; one that runs short lengthens
// its steps, so it still reaches its end, but may miss far clouds. A level ray through broken cloud
// needs up to about 230. `requested` 0: the default.
inline constexpr std::uint32_t kDefaultSteps = 256;
[[nodiscard]] constexpr std::uint32_t effective_steps(std::uint32_t requested) noexcept {
    const std::uint32_t steps = requested != 0 ? requested : kDefaultSteps;
    return steps < 4 ? 4 : (steps > 256 ? 256 : steps);
}

// What scales a ray's first steps, in the open and in each cloud, by 0.5 to 1.5.
enum class StepOffset : std::uint8_t {
    World,  // the dither of the world cell where the ray enters the layer: new as the eye moves
    Fixed,  // one value per march pixel, the same every frame and in both eyes
    Off,    // nothing: neighbouring rays step alike, and a ray steps alike from frame to frame
};
[[nodiscard]] std::string_view offset_name(StepOffset o) noexcept;
[[nodiscard]] std::optional<StepOffset> parse_offset(std::string_view name) noexcept;

// What cloud_body (shaders/clouds_shape.h) adds to the weather so that `coverage` (0..1) is the
// share of the sky with cloud overhead (optical depth over 0.1), in either quality. 0: no cloud
// anywhere; 1: closed.
[[nodiscard]] double cover_offset(Quality quality, double coverage) noexcept;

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
// March image size for eyes of these fields of view (one image holds them all, so the
// coarsest axis of any eye sets it). Kept between a quarter of the target (below that the
// depth footprint scan misses pixels) and the target's own size.
[[nodiscard]] Extent2 march_extent_by_angle(Extent2 target, std::span<const Fov> eyes,
                                            double scale) noexcept;

}  // namespace viper::render::clouds
