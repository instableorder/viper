// The clouds of one sky. When it is made the GPU lays eddies of every size over the water
// in the air (clouds_weather.hpp, shaders/clouds_weather_eddies.comp); where there is more water
// than the air can hold is cloud. The field stays as it is.
//
//   field   that excess of water, and how strong the eddies are that are too small for it
//   clear   how far it is to the next cloud, and over that to the next thin one
//   open    does not change with the sun, unless it is light that goes every way
//   sun     follows the sun, a part in each frame
//
// The others: clouds_field.hpp.
#pragma once

#include "clouds_field.hpp"
#include "clouds_kit.hpp"
#include "context.hpp"

#include <viper/render/clouds_weather.hpp>

#include <array>
#include <memory>

namespace viper::render {

class CloudsWeather final : public CloudsField {
public:
    // Makes the clouds. `across`: linear, repeats over the ground only.
    CloudsWeather(RenderContext& ctx, const clouds::Weather& weather, VkSampler across);
    ~CloudsWeather() override;
    CloudsWeather(const CloudsWeather&) = delete;
    CloudsWeather& operator=(const CloudsWeather&) = delete;
    CloudsWeather(CloudsWeather&&) = delete;
    CloudsWeather& operator=(CloudsWeather&&) = delete;

    Changed prepare(PrepareContext& ctx, const Now& now, Image& ground) override;
    [[nodiscard]] bool settled() const noexcept override { return lit_ && next_part_ == 0; }
    [[nodiscard]] std::array<int, 2> ground_size() const noexcept override {
        return {VIPER_WEATHER_GROUND_SIZE, 1};
    }

private:
    [[nodiscard]] bool stir(CloudsKit& kit, const clouds::Weather& weather);
    [[nodiscard]] bool look_around(CloudsKit& kit, const Image& occupied);
    // Lights the clouds: `parts` of kLightParts, from `first` on, and the same parts of the depth
    // of cloud over the ground.
    static constexpr int kLightParts = 8;
    void add_light_pass(PrepareContext& ctx, float3 to_sun, Image& ground, int first, int parts);
    // Of clouds stored as shapes, the light that goes every way (clouds_weather_thrown.comp). After
    // all of add_light_pass it has to be made anew, which takes some tenths of a second: until
    // throw_left_ is 0 some calls later. After that each call brings one of kThrownSlices up to
    // where the sun is.
    static constexpr int kThrownTurns = 7;
    static constexpr int kThrownSlabs = 8;
    static constexpr int kThrownSlices = VIPER_WEATHER_LIGHT_SIZE / 8 * kThrownSlabs;
    void add_thrown_pass(PrepareContext& ctx, float3 to_sun, int slice);

    RenderContext& ctx_;
    bool layered_ = false;      // flat closed layers, no towers
    float over_ground_ = 0.0F;  // how high their base is over it, about (m)
    float most_water_ = 0.0F;   // g/kg
    float most_high_ = 0.0F;    // the same in the upper storey
    int throw_left_ = 0;        // pieces of kThrownTurns times kThrownSlabs
    // The sun they were last lit by, and the next part to renew.
    sim::Vec3 lit_by_;
    bool lit_ = false;
    int next_part_ = 0;
    VkSampler across_ = VK_NULL_HANDLE;
    std::unique_ptr<CloudsKit> light_;
    VkDescriptorSet light_set_ = VK_NULL_HANDLE;
    VkDescriptorSet ground_set_ = VK_NULL_HANDLE;
    VkDescriptorSet thrown_set_ = VK_NULL_HANDLE;
    VkImage ground_ = VK_NULL_HANDLE;  // what ground_set_ writes
};

}  // namespace viper::render
