// The ray inspector: what each ray of the cloud march does (shaders/clouds_rays.glsl), as a picture
// and as numbers. Its march shaders are the others with counters in them, built when it is first
// asked for; the clouds they draw are the same, the time they take is not. Only for the weather's
// clouds with a far view.
#pragma once

#include "context.hpp"

#include <viper/render/clouds.hpp>
#include <viper/render/graph.hpp>

#include <array>
#include <string_view>
#include <vector>

namespace viper::render {

class CloudsRays {
public:
    struct Pipes {
        VkPipeline near = VK_NULL_HANDLE;
        VkPipeline shared = VK_NULL_HANDLE;  // only for a headset
        VkPipeline far = VK_NULL_HANDLE;
        VkPipeline picture = VK_NULL_HANDLE;
        VkPipeline waiting = VK_NULL_HANDLE;
        [[nodiscard]] std::array<VkPipeline*, 5> all() {
            return {&near, &shared, &far, &picture, &waiting};
        }
        void destroy(Gpu& gpu);
    };

    // `march`, `picture`: the layouts of set 1 for the marches and for the last step; `far`: of
    // what the far march writes.
    CloudsRays(RenderContext& ctx, VkDescriptorSetLayout march, VkDescriptorSetLayout far,
               VkDescriptorSetLayout picture);
    ~CloudsRays();
    CloudsRays(const CloudsRays&) = delete;
    CloudsRays& operator=(const CloudsRays&) = delete;

    // Null (logged once) if they cannot be built.
    [[nodiscard]] const Pipes* pipes(const TargetFormat& format, VkFormat image, VkFormat distance);
    void retain_pipelines(std::span<const TargetFormat> used);

    // Before the marches of a frame, and after them.
    void add_clear_pass(RenderGraph& graph, std::uint32_t slot);
    void add_count_pass(RenderGraph& graph, std::uint32_t slot);

    [[nodiscard]] VkPipelineLayout march_layout() const noexcept { return march_layout_; }
    [[nodiscard]] VkPipelineLayout far_layout() const noexcept { return far_layout_; }
    [[nodiscard]] VkPipelineLayout picture_layout() const noexcept { return picture_layout_; }
    // Set 2 of the march and the picture, 3 of the far march.
    [[nodiscard]] VkDescriptorSet set() const noexcept { return set_; }
    [[nodiscard]] std::vector<BufferAccess> written(BufferUse use) {
        return {{&rays_, use}, {&totals_, use}};
    }
    [[nodiscard]] BufferAccess shown() { return {&rays_, BufferUse::StorageReadGraphics}; }
    // Of the last frame that the card has finished: the near, the shared and the far march.
    [[nodiscard]] const std::vector<clouds::RayCounts>& counts() const noexcept { return counts_; }

private:
    RenderContext& ctx_;
    bool ok_ = false;
    Buffer rays_;
    Buffer totals_;
    std::array<Buffer, kFramesInFlight> readback_{};
    std::array<bool, kFramesInFlight> pending_{};
    VkDescriptorSetLayout set_layout_ = VK_NULL_HANDLE;
    VkPipelineLayout march_layout_ = VK_NULL_HANDLE;
    VkPipelineLayout far_layout_ = VK_NULL_HANDLE;
    VkPipelineLayout picture_layout_ = VK_NULL_HANDLE;
    VkDescriptorSet set_ = VK_NULL_HANDLE;
    FormatCache<Pipes> pipes_;
    std::vector<clouds::RayCounts> counts_;
};

}  // namespace viper::render
