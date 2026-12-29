// The clouds of a weather that is not the same everywhere (clouds::Place), around the aircraft: in
// boxes, one in the other, the wider the coarser (shaders/clouds_boxes.h). Low clouds are shapes
// that need nothing but the numbers of their place (shaders/clouds_low_shapes.glsl), so any part of
// a box can be made at any time.
//
//   field, clear, sun, open   of all boxes, one over the other
//   ground                    the depth of cloud over the ground (the caller's), a map for each box
//
// The rest is as in one sky that repeats (clouds_weather_pass.hpp).
#pragma once

#include "clouds_field.hpp"
#include "clouds_kit.hpp"
#include "context.hpp"

#include <viper/render/clouds_weather.hpp>

#include <array>
#include <memory>
#include <vector>

namespace viper::render {

class CloudsAround final : public CloudsField {
public:
    // `places`: over VIPER_AROUND_M. `across`: linear, repeats over the ground only.
    CloudsAround(RenderContext& ctx, const clouds::Weather& weather,
                 const std::vector<clouds::Place>& places, VkSampler across);
    ~CloudsAround() override;
    CloudsAround(const CloudsAround&) = delete;
    CloudsAround& operator=(const CloudsAround&) = delete;
    CloudsAround(CloudsAround&&) = delete;
    CloudsAround& operator=(CloudsAround&&) = delete;

    Changed prepare(PrepareContext& ctx, const Now& now, Image& ground) override;
    [[nodiscard]] bool settled() const noexcept override { return lit_ && next_part_ == 0; }
    [[nodiscard]] std::array<int, 2> ground_size() const noexcept override {
        return {VIPER_BOX_GROUND_SIZE, VIPER_BOXES};
    }
    [[nodiscard]] bool boxes() const noexcept override { return true; }

private:
    // A piece of work: cells of a box, `from` and `size` along the ground, some layers of it.
    struct Part {
        int box = 0;
        std::array<int, 2> from{};
        std::array<int, 2> size{};
        int first = 0;
        int layers = 0;
    };
    // The layers of light that are worked on at once.
    static constexpr int kSlab = 8;
    static constexpr int kSlabs = VIPER_BOX_LIGHT_LAYERS / kSlab;
    static constexpr int kThrownTurns = 7;
    // The rows of a slab that are brought up to where the sun is in one frame, and how many slabs.
    static constexpr int kRows = 16;
    static constexpr int kThrownParts = kSlabs * VIPER_BOX_LIGHT_SIZE / kRows;

    [[nodiscard]] static Part slab(int i);
    [[nodiscard]] gpu::WeatherPush push_for(const Part& part) const;
    // Makes all boxes around middle_, at once.
    [[nodiscard]] bool make_all();
    void light(PrepareContext& ctx, Image& ground, std::vector<int> grounds,
               std::vector<int> slabs);
    struct Throw {
        int turn = 0;  // clouds_weather_thrown.comp, pc.axis
        Part part;
    };
    void throw_light(PrepareContext& ctx, std::vector<Throw> throws);

    RenderContext& ctx_;
    clouds::Weather weather_;
    std::unique_ptr<CloudsKit> kit_;
    Image places_;
    Image wet_;
    Image occupied_;
    std::array<Image, 2> ways_;
    float2 middle_;  // of all boxes in the field (m)
    bool made_ = false;
    float3 to_sun_;
    sim::Vec3 lit_by_;
    bool lit_ = false;
    int next_part_ = 0;
    int throw_left_ = 0;  // slabs times kThrownTurns
    VkDescriptorSet store_set_ = VK_NULL_HANDLE;
    std::array<VkDescriptorSet, 3> clear_sets_{};  // one for each axis
    VkDescriptorSet sun_set_ = VK_NULL_HANDLE;
    VkDescriptorSet ground_set_ = VK_NULL_HANDLE;
    VkDescriptorSet thrown_set_ = VK_NULL_HANDLE;
    VkImage ground_ = VK_NULL_HANDLE;  // what ground_set_ writes
};

}  // namespace viper::render
