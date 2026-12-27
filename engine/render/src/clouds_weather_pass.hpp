// The clouds of --clouds-field weather: grown, not modelled. At start a map says where masses of
// cloud are (clouds_weather.hpp); they are put there as air that floats at rest, and then the GPU
// simulates that air for some minutes of its time: water condenses and warms it, it rises, folds
// and mixes with the dry air around it. What has become of the masses then is stored finer than it
// was simulated, with knobs and threads at the rims, and stays as it is.
//
//   field   metres inside a cloud, about, and how firm it is (shaders/clouds_weather_field.comp)
//   noise   the finest detail, added near the eye
//   clear   how far it is to the next cloud
//   open    how open each place is to the sky and to the ground
//   sun     how much cloud there is towards the sun; it follows the sun, a part in each frame
#pragma once

#include "context.hpp"
#include "feature.hpp"

#include <viper/render/clouds_weather.hpp>

#include <memory>

namespace viper::render {

class WeatherKit;  // the shaders and what they read and write

class CloudsWeather {
public:
    // Grows and stores the clouds. `across`: linear, repeats over the ground only.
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
    Image open;
    Image sun;

private:
    [[nodiscard]] bool grow(WeatherKit& kit, const clouds::Weather& weather, Image& water);
    [[nodiscard]] bool lay(const clouds::Weather& weather, Image& maps);
    [[nodiscard]] bool measure(WeatherKit& kit, const clouds::Weather& weather, const Image& water,
                               Image& distances);
    [[nodiscard]] bool comb(WeatherKit& kit, const clouds::Weather& weather, Image& distances);
    [[nodiscard]] bool store(WeatherKit& kit, const clouds::Weather& weather, const Image& from);

    RenderContext& ctx_;
    bool ok_ = false;
    float height_ = 0.0F;
    VkSampler across_ = VK_NULL_HANDLE;
    std::unique_ptr<WeatherKit> light_;
    VkDescriptorSet light_set_ = VK_NULL_HANDLE;
    VkDescriptorSet ground_set_ = VK_NULL_HANDLE;
    VkImage ground_ = VK_NULL_HANDLE;  // what ground_set_ writes
};

}  // namespace viper::render
