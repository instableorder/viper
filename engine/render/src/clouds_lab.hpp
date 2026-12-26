// EXPERIMENT: the clouds of Cloud Lab (https://github.com/lovisdotio/cloud-lab, MIT License,
// data/clouds-lab/LICENSE) as a wide field, in place of our own cumulus (--clouds-field lab).
#pragma once

#include "context.hpp"
#include "feature.hpp"

#include <cstdint>
#include <span>
#include <string_view>
#include <vector>

namespace viper::render {

// In clouds_pass.cpp: an image that shaders read, all mips packed one after the other.
bool upload_cloud_image(Gpu& g, Image& image, const ImageDesc& desc, std::uint32_t texel_bytes,
                        std::span<const std::uint8_t> bytes, std::string_view name);

class CloudsLab {
public:
    // Bakes the field. `sampler`: linear, repeats over the ground only; `everywhere`: in height
    // too.
    CloudsLab(RenderContext& ctx, VkSampler sampler, VkSampler everywhere, const Image& sun_depth);
    ~CloudsLab();
    CloudsLab(const CloudsLab&) = delete;
    CloudsLab& operator=(const CloudsLab&) = delete;

    [[nodiscard]] bool ok() const noexcept { return ok_; }
    // Lights the field for the sun of this frame: `parts` of kLightParts, from `first` on.
    static constexpr int kLightParts = 8;
    void add_light_pass(PrepareContext& ctx, Image& sun_depth, const std::array<float, 4>& layer,
                        int first, int parts);

    Image cells;     // the noise
    Image field;     // distance to the surface, density
    Image lighting;  // sun, sky, light from inside, light from below
    Image clear;     // how far it is to the next cloud

private:
    RenderContext& ctx_;
    bool ok_ = false;
    VkSampler sampler_;
    VkDescriptorSetLayout set_layout_ = VK_NULL_HANDLE;
    VkPipelineLayout layout_ = VK_NULL_HANDLE;
    VkDescriptorSet set_ = VK_NULL_HANDLE;
    VkImageView field_top_ = VK_NULL_HANDLE;
    VkImageView lighting_top_ = VK_NULL_HANDLE;
    VkPipeline field_pipe_ = VK_NULL_HANDLE;
    VkPipeline light_pipe_ = VK_NULL_HANDLE;
    VkPipeline sun_pipe_ = VK_NULL_HANDLE;
    Image form_;
    Buffer occupied_;
};

}  // namespace viper::render
