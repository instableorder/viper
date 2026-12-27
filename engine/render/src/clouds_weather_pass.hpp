// The clouds of --clouds-field weather. At start the GPU lays eddies of every size over the water
// in the air (clouds_weather.hpp, shaders/clouds_weather_eddies.comp); where there is more water
// than the air can hold is cloud. The field stays as it is.
//
//   field   that excess of water, and how strong the eddies are that are too small for it
//   noise   those eddies, added near the eye
//   clear   how far it is to the next cloud, and to the next thin one
//   soft    thin soft cloud, in air that is nearly wet enough to be cloud
//   open    how open each place is to the sky and to the ground
//   sun     how much cloud there is towards the sun; it follows the sun, a part in each frame
//   veils   maps of the veils of ice high above (shaders/clouds_veils.glsl), a layer for each kind
#pragma once

#include "context.hpp"
#include "feature.hpp"

#include <viper/render/clouds_weather.hpp>

#include <array>
#include <memory>
#include <shared.h>

namespace viper::render {

class WeatherKit;  // the shaders and what they read and write

class CloudsWeather {
public:
    // Makes the clouds. `across`: linear, repeats over the ground only.
    CloudsWeather(RenderContext& ctx, const clouds::Weather& weather, VkSampler across);
    ~CloudsWeather();
    CloudsWeather(const CloudsWeather&) = delete;
    CloudsWeather& operator=(const CloudsWeather&) = delete;
    CloudsWeather(CloudsWeather&&) = delete;
    CloudsWeather& operator=(CloudsWeather&&) = delete;

    [[nodiscard]] bool ok() const noexcept { return ok_; }
    // Of the highest cloud above the base (m).
    [[nodiscard]] float height() const noexcept { return height_; }
    // Lights the clouds: `parts` of kLightParts, from `first` on. Before the first goes the depth
    // of cloud over the ground, into the lowest layer of `ground`.
    static constexpr int kLightParts = 8;
    void add_light_pass(PrepareContext& ctx, float3 to_sun, Image& ground, int first, int parts);

    Image field;
    Image noise;
    Image clear;
    Image soft;
    Image open;
    Image sun;
    Image veils;
    // clouds_veils.glsl: the height, thickness, depth and halo of each.
    [[nodiscard]] const std::array<std::array<float, 4>, VIPER_VEILS>& veil_numbers()
        const noexcept {
        return veil_numbers_;
    }
    // `air` in clouds_weather.glsl.
    [[nodiscard]] const std::array<float, 4>& air() const noexcept { return air_; }
    // Whether the low clouds are stored as shapes (clouds_weather.glsl).
    [[nodiscard]] bool shapes() const noexcept { return shapes_; }

private:
    [[nodiscard]] bool stir(WeatherKit& kit, const clouds::Weather& weather);
    [[nodiscard]] bool look_around(WeatherKit& kit, const Image& occupied);
    [[nodiscard]] bool veil(WeatherKit& kit, const clouds::Weather& weather);

    RenderContext& ctx_;
    bool ok_ = false;
    float height_ = 0.0F;
    std::array<float, 4> air_{};
    bool shapes_ = false;
    std::array<std::array<float, 4>, VIPER_VEILS> veil_numbers_{};
    VkSampler across_ = VK_NULL_HANDLE;
    std::unique_ptr<WeatherKit> light_;
    VkDescriptorSet light_set_ = VK_NULL_HANDLE;
    VkDescriptorSet ground_set_ = VK_NULL_HANDLE;
    VkImage ground_ = VK_NULL_HANDLE;  // what ground_set_ writes
};

}  // namespace viper::render
