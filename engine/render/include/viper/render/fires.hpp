// The parts of fires on the ground (features::kFires) that need no GPU: the noise their smoke
// billows with, and how it rises in the wind. The shape of the smoke is in shaders/fire_shape.h,
// which the unit tests run as it is.
#pragma once

#include <viper/render/math.hpp>

#include <array>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace viper::render::fires {

// Voxels along each side of the noise.
inline constexpr std::uint32_t kNoiseSize = 128;
inline constexpr std::uint32_t kNoiseMips = 6;  // down to 4

// R8 voxels of all mips, the finest first; it repeats on every side. Billows, as round heads with
// clefts between them, smaller ones on them, and smaller ones on those, each bent a little by
// eddies: all in one, since a look at each size in turn, where the last one has put it, takes the
// GPU several times as long. 0.5 on average. The same every time.
[[nodiscard]] std::vector<std::uint8_t> bake_noise();

// How far the smoke of a fire can be followed.
struct Rise {
    double bend;  // of its axis (smoke_way in fire_shape.h), 1/m
    double way;   // along the axis (m)
    double top;   // height of the axis there (m)
};
// `width` of the fire (m), `wind` at it (m/s). A plume leans over with the square of the wind, and
// the less the more heat carries it (Briggs 1975: it has risen by 1.6 F^(1/3) x^(2/3) / u after x
// metres, F the heat; the parabola meets that after a kilometre).
[[nodiscard]] Rise rise(double width, double wind) noexcept;

// Boxes one after the other that hold all of the smoke and the flames, cut by planes across the
// line from the fire to the smoke's end: a single one around a bent column of some kilometres would
// be mostly air, and each pixel it covers costs time.
struct Boxes {
    float ahead;  // the line in the fire's axes (fire_shape.h): x,
    float up;     // and z
    struct Box {  // x along the line, y as the fire's, z across it, over the line
        float3 low;
        float3 high;
    };
    std::array<Box, 8> boxes;  // from the fire on
};
[[nodiscard]] Boxes boxes(double width, const Rise& rise) noexcept;

}  // namespace viper::render::fires
