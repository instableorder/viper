// The clouds feature's pure parts (features::kClouds, DR-56): the layer shell,
// the world-anchored dither and noise coordinates, and the baked noise volume.
// Each has a counterpart in shaders/clouds.glsl that does the same arithmetic
// (the shell root solvers differ in form only: plain -b +/- s here in double,
// the cancellation-free stable_roots there in float, agreeing where it
// matters); the unit tests pin this side down, and the GPU side follows it by
// construction.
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
#include <span>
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

// A range along a ray (m from its origin).
struct Interval {
    double enter = 0.0;
    double exit = 0.0;
};

// Where a ray from the eye lies inside the shell (base to top, heights above
// the ellipsoid), in order along the ray, from distance 0 on. `mu` is the
// cosine between the ray and the geodetic up. Two pieces only if the ray dips
// through the hole under the shell and comes out again; the second piece can
// start well inside kMaxRangeM (a ray dipping just under the base from just
// above it re-enters after about 9 km), so the GLSL march covers it by
// marching through the hole. None if it never meets the shell.
struct ShellHits {
    std::array<Interval, 2> pieces{};
    int count = 0;
};
[[nodiscard]] ShellHits intersect_shell(double eye_height_m, double mu, double planet_radius_m,
                                        double base_m, double top_m) noexcept;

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

// How much the march costs per pixel: the crude setting is the cheap core, the target
// setting adds detail erosion, a multiple-scattering approximation and more steps
// (DR-56: a cost for a visibly cheaper cloud is not the number asked for, so both
// are first-class and the benchmark states which one it ran).
enum class Quality : std::uint8_t { Crude, Target };
inline constexpr std::uint32_t kCrudeSteps = 24;
inline constexpr std::uint32_t kTargetSteps = 64;
// Steps for a setting: `requested` if given (0: the quality's own), kept within what the shader
// can use.
[[nodiscard]] constexpr std::uint32_t effective_steps(Quality quality,
                                                      std::uint32_t requested) noexcept {
    const std::uint32_t steps =
        requested != 0 ? requested : (quality == Quality::Target ? kTargetSteps : kCrudeSteps);
    return steps < 4 ? 4 : (steps > 256 ? 256 : steps);
}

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
