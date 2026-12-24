// Terrain in the scene pass: the streaming quadtree (TerrainRenderer), its
// upload pass, and the pipelines that draw the selected nodes and the
// backdrop around the theatre. A feature (feature.hpp): extract selects the
// nodes for every camera of every view, prepare uploads what finished
// loading, and each view draws the selected nodes.
#pragma once

#include "context.hpp"
#include "feature.hpp"

#include <viper/render/stress_shadow.hpp>
#include <viper/render/terrain_renderer.hpp>

#include <array>
#include <memory>

namespace viper::render {

class TerrainPass final : public Feature {
public:
    // Opens the theatre; ok() is false if it cannot be loaded.
    TerrainPass(RenderContext& ctx, const TerrainOptions& options);
    ~TerrainPass() override;

    [[nodiscard]] bool ok() const noexcept { return ok_; }
    [[nodiscard]] const TerrainRenderer& streamer() const noexcept { return *terrain_; }
    [[nodiscard]] TerrainRenderer& streamer() noexcept { return *terrain_; }

    [[nodiscard]] std::string_view name() const override { return "terrain"; }
    [[nodiscard]] FeatureMask bit() const override { return features::kTerrain; }
    [[nodiscard]] bool create_pipelines(const TargetFormat& format) override;
    void retain_pipelines(std::span<const TargetFormat> used) override;
    // Select nodes for every camera and queue what is missing.
    void extract(const Scene& scene, std::span<const CullView> cull, std::uint32_t slot) override;
    // Copy finished nodes to the GPU through this frame slot's staging buffer.
    void prepare(PrepareContext& ctx) override;
    void scene_uses(std::vector<ImageUse>& images, std::vector<BufferAccess>& buffers) override;
    void draw_scene(PassContext& pass, const ViewContext& view) const override;

private:
    static constexpr VkDeviceSize kStagingBytes = 24ULL << 20;

    // The shadow cache pass (terrain_horizon.comp) for this frame's jobs.
    void add_shadow_pass(PrepareContext& ctx);

    RenderContext& ctx_;
    bool ok_ = false;
    VkDescriptorSetLayout shadow_set_layout_ = VK_NULL_HANDLE;
    VkDescriptorSet shadow_set_ = VK_NULL_HANDLE;
    VkPipelineLayout shadow_layout_ = VK_NULL_HANDLE;
    VkPipeline shadow_pipe_ = VK_NULL_HANDLE;
    std::unique_ptr<TerrainRenderer> terrain_;
    std::array<Buffer, kFramesInFlight> staging_{};
    VkSampler sampler_ = VK_NULL_HANDLE;
    VkSampler repeat_sampler_ = VK_NULL_HANDLE;   // detail materials
    VkSampler nearest_sampler_ = VK_NULL_HANDLE;  // surface classes
    VkDescriptorSetLayout set_layout_ = VK_NULL_HANDLE;
    VkDescriptorSet set_ = VK_NULL_HANDLE;
    VkPipelineLayout layout_ = VK_NULL_HANDLE;
    struct Pipes {
        VkPipeline nodes = VK_NULL_HANDLE;
        // Receiving the sun maps, by stress::SunFilter.
        std::array<VkPipeline, stress::kSunFilters.size()> nodes_shadowed{};
        VkPipeline backdrop = VK_NULL_HANDLE;
        void destroy(Gpu& gpu) {
            gpu.destroy_later(nodes);
            for (VkPipeline& p : nodes_shadowed) {
                gpu.destroy_later(p);
            }
            gpu.destroy_later(backdrop);
        }
    };
    FormatCache<Pipes> pipes_;
    std::uint32_t backdrop_material_ = UINT32_MAX;  // in the material table
};

}  // namespace viper::render
