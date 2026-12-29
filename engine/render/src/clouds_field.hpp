// The clouds as the march reads them (shaders/clouds_weather.glsl), whoever has made them: one sky
// in a square that repeats (CloudsWeather), or the weather around the aircraft (CloudsAround).
#pragma once

#include "context.hpp"
#include "feature.hpp"

#include <viper/render/clouds_weather.hpp>
#include <viper/render/math.hpp>
#include <viper/sim/vec.hpp>

#include <array>
#include <shared.h>
#include <vector>

namespace viper::render {

class CloudsField {
public:
    CloudsField() = default;
    virtual ~CloudsField() = default;
    CloudsField(const CloudsField&) = delete;
    CloudsField& operator=(const CloudsField&) = delete;
    CloudsField(CloudsField&&) = delete;
    CloudsField& operator=(CloudsField&&) = delete;

    // False (logged) if they could not be made.
    [[nodiscard]] bool ok() const noexcept { return ok_; }

    struct Now {
        sim::Vec3 sun;     // towards it (ECEF)
        float3 field_sun;  // clouds::field_sun
        float2 eye;        // its place in the field (m)
    };
    struct Changed {
        bool ground = false;  // the depth of cloud over the ground
        bool all = false;     // so much that no picture of them from before is of use
    };
    // Renews what has to follow the sun and the aircraft, a part of it in each frame. `ground`: the
    // maps of the depth of cloud over the ground, of the size ground_size().
    virtual Changed prepare(PrepareContext& ctx, const Now& now, Image& ground) = 0;
    // The weather has gone on (clouds::Weather::around): the same map with other numbers.
    virtual void set_places(const std::vector<clouds::Place>& /*places*/) {}
    // Nothing is left to be renewed as long as nothing moves.
    [[nodiscard]] virtual bool settled() const noexcept = 0;
    // Texels along each side of a map over the ground, and how many maps there are.
    [[nodiscard]] virtual std::array<int, 2> ground_size() const noexcept = 0;
    // Whether they lie in boxes around the aircraft (shaders/clouds_boxes.h).
    [[nodiscard]] virtual bool boxes() const noexcept { return false; }

    Image field;  // how much more water there is than the air can hold, or shapes; and small eddies
    Image noise;  // those eddies, added near the eye
    Image clear;  // how far it is to the next cloud
    Image soft;   // thin soft cloud, in air that is nearly wet enough to be cloud
    Image open;   // how open each place is to the sky and to the ground, or what light goes every
                  // way there
    Image sun;    // how much cloud there is towards the sun
    Image veils;  // maps of the veils of ice high above (shaders/clouds_veils.glsl), a layer for
                  // each kind
    // clouds_veils.glsl: the height, thickness, depth and halo of each.
    std::array<std::array<float, 4>, VIPER_VEILS> veil_numbers{};

    // Between which heights over the base there is any cloud (m).
    [[nodiscard]] float low() const noexcept { return low_; }
    [[nodiscard]] float high() const noexcept { return high_; }
    // `air` in clouds_weather.glsl.
    [[nodiscard]] const std::array<float, 4>& air() const noexcept { return air_; }
    // Whether the low clouds are stored as shapes (clouds_weather.glsl).
    [[nodiscard]] bool shapes() const noexcept { return shapes_; }
    // Whether they are lit by light followed from droplet to droplet (clouds_weather_thrown.comp).
    [[nodiscard]] bool glows() const noexcept { return glows_; }

protected:
    bool ok_ = false;
    float low_ = 0.0F;
    float high_ = 0.0F;
    std::array<float, 4> air_{};
    bool shapes_ = false;
    bool glows_ = false;
};

// One minus the cosine of the angle between two unit vectors, without its rounding.
[[nodiscard]] inline double apart(const sim::Vec3& a, const sim::Vec3& b) {
    const sim::Vec3 d = a - b;
    return 0.5 * sim::dot(d, d);
}

}  // namespace viper::render
