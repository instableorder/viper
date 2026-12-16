// Terrain in the scene pass: the streaming quadtree (TerrainRenderer), its
// upload pass, and the pipeline that draws the selected nodes.
#pragma once

#include "context.hpp"

#include <viper/render/terrain_renderer.hpp>

#include <array>
#include <memory>

namespace viper::render {

class TerrainPass {
public:
    // Opens the theatre; ok() is false if it cannot be loaded.
    TerrainPass(RenderContext& ctx, const TerrainOptions& options);
    TerrainPass(const TerrainPass&) = delete;
    TerrainPass& operator=(const TerrainPass&) = delete;
    TerrainPass(TerrainPass&&) = delete;
    TerrainPass& operator=(TerrainPass&&) = delete;
    ~TerrainPass();

    [[nodiscard]] bool ok() const noexcept { return ok_; }
    [[nodiscard]] const TerrainRenderer& streamer() const noexcept { return *terrain_; }

    // Select nodes for these views and queue what is missing.
    void update(std::span<const CullView> views) { terrain_->update(views); }
    // Sun direction (ECEF) for the sharp mode's terrain shadows.
    void set_sun(const sim::Vec3& sun_ecef) { terrain_->set_sun(sun_ecef); }
    // Copy finished nodes to the GPU through this frame slot's staging buffer.
    void add_upload_pass(RenderGraph& graph, std::uint32_t slot);
    // Sharp mode: refresh the cached sun visibility of this frame's jobs.
    void add_shadow_pass(RenderGraph& graph, VkDescriptorSet frame_set);

    void create_pipelines(const TargetFormat& format);
    void draw(PassContext& ctx, VkDescriptorSet frame_set, const sim::Vec3& ref_eye) const;

private:
    static constexpr VkDeviceSize kStagingBytes = 24ULL << 20;

    RenderContext& ctx_;
    bool ok_ = false;
    std::unique_ptr<TerrainRenderer> terrain_;
    std::array<Buffer, kFramesInFlight> staging_{};
    VkSampler sampler_ = VK_NULL_HANDLE;
    VkDescriptorSetLayout set_layout_ = VK_NULL_HANDLE;
    VkDescriptorSet set_ = VK_NULL_HANDLE;
    VkPipelineLayout layout_ = VK_NULL_HANDLE;
    VkPipeline pipe_ = VK_NULL_HANDLE;
    // Sun visibility compute (sharp mode).
    VkDescriptorSetLayout shadow_set_layout_ = VK_NULL_HANDLE;
    VkDescriptorSet shadow_set_ = VK_NULL_HANDLE;
    VkPipelineLayout shadow_layout_ = VK_NULL_HANDLE;
    VkPipeline shadow_pipe_ = VK_NULL_HANDLE;
};

}  // namespace viper::render
