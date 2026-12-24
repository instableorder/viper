// The stress scene in the scene pass (features::kStress, DR-56): a generic
// mesh pool, an instance table, one GPU cull per frame and indirect draws. It
// knows nothing of where its content came from (stress_content.hpp); the stress
// scene file is its first client.
//
// Load (once, waited for): every mesh goes into one vertex buffer and one
// index buffer; every instance (scene frame transform, mesh, material,
// bounding sphere) into one table. Per frame:
//
//   extract    the cull parameters for the main view's eyes (one cull against
//              the union of their frusta; other views do not select this
//              feature and draw none of it), and last frames' counts;
//   stress clear, stress cull   (compute, stress_cull.comp): the commands and
//              visible lists for this frame, compacted on the GPU;
//   stress readback   the counts, for the overlay and the bench;
//   shadow ...  with sun shadows on, the sun maps (stress_sun_maps.hpp);
//   draw_scene each view that selects it: unique meshes (buildings, ribbons) with
//              vkCmdDrawIndexedIndirectCount, one draw per kept instance;
//              instanced meshes (trees) with one vkCmdDrawIndexedIndirect each.
//
// Device features: multiDrawIndirect and drawIndirectFirstInstance are needed
// by unique meshes, and load() fails (logged) without them; drawIndirectCount
// (VK_KHR_draw_indirect_count) is used where the device has it, else the unique
// draws are one indirect draw of every instance's slot, the unused ones empty.
// A scene that is not loaded costs nothing and requires none of them.
#pragma once

#include "context.hpp"
#include "feature.hpp"
#include "stress_sun_maps.hpp"

#include <viper/render/stress_content.hpp>
#include <viper/render/stress_cull.hpp>
#include <viper/render/stress_shadow.hpp>

#include <array>
#include <cstdint>
#include <memory>
#include <optional>
#include <span>
#include <string_view>
#include <vector>

namespace viper::render {

class StressPass final : public Feature {
public:
    explicit StressPass(RenderContext& ctx);
    ~StressPass() override;

    // Upload the content and make the cull pipeline; false (logged) if the GPU
    // cannot take it. `verify` keeps the instances for a CPU cull to compare the
    // GPU's counts with each frame (the smoke run's check).
    [[nodiscard]] bool load(const stress::StressContent& content, bool verify);
    [[nodiscard]] const StressStats& stats() const noexcept { return stats_; }

    // The terrain has finished loading: a frozen sun map may be taken now.
    void set_settled(bool settled) noexcept { settled_ = settled; }
    // Set if this frame's main view receives sun shadows (after extract()): how.
    [[nodiscard]] std::optional<stress::SunFilter> sun_shadows() const noexcept {
        return sun_active_ ? std::optional{sun_filter_} : std::nullopt;
    }
    // Null until shadows were first switched on.
    [[nodiscard]] const StressSunMaps* sun_maps() const noexcept { return sun_maps_.get(); }

    [[nodiscard]] std::string_view name() const override { return "stress"; }
    [[nodiscard]] FeatureMask bit() const override { return features::kStress; }
    [[nodiscard]] bool create_pipelines(const TargetFormat& format) override;
    void retain_pipelines(std::span<const TargetFormat> used) override;
    void extract(const Scene& scene, std::span<const CullView> cull, std::uint32_t slot) override;
    void prepare(PrepareContext& ctx) override;
    void scene_uses(std::vector<ImageUse>& images, std::vector<BufferAccess>& buffers) override;
    void draw_scene(PassContext& pass, const ViewContext& view) const override;

private:
    struct Pipes {
        VkPipeline draw = VK_NULL_HANDLE;
        // Receiving the sun maps, by stress::SunFilter.
        std::array<VkPipeline, stress::kSunFilters.size()> draw_shadowed{};
        void destroy(Gpu& gpu) {
            gpu.destroy_later(draw);
            for (VkPipeline& p : draw_shadowed) {
                gpu.destroy_later(p);
            }
        }
    };
    struct Expected {  // what the CPU cull kept for a frame, by slot
        std::uint32_t unique = 0;
        std::uint32_t instanced = 0;
        bool valid = false;
    };

    void read_back(std::uint32_t slot);
    void extract_shadows(const Scene& scene, std::span<const CullView> cull, std::size_t eyes);
    void read_back_shadows(std::uint32_t slot);

    RenderContext& ctx_;
    bool loaded_ = false;
    bool count_draw_ = false;  // vkCmdDrawIndexedIndirectCount
    bool verify_ = false;
    bool active_ = false;  // this frame has a main view to cull for
    std::uint32_t slot_ = 0;
    std::uint32_t unique_total_ = 0;
    std::uint32_t instanced_total_ = 0;
    std::uint32_t instanced_slots_ = 0;              // instanced meshes
    std::vector<std::int32_t> instanced_list_base_;  // per instanced slot: where its kept instances
                                                     // start in the visible list
    stress::SceneFrame frame_;
    Buffer vertices_, indices_, instances_, meshes_, materials_;
    Buffer commands_, counters_, visible_;
    std::array<Buffer, kFramesInFlight> cull_params_{};  // host visible, per frame in flight
    std::array<Buffer, kFramesInFlight> readback_{};
    std::array<bool, kFramesInFlight> readback_pending_{};
    std::array<Expected, kFramesInFlight> expected_{};
    std::array<VkDescriptorSet, kFramesInFlight> sets_{};
    VkDescriptorSetLayout set_layout_ = VK_NULL_HANDLE;
    VkPipelineLayout layout_ = VK_NULL_HANDLE;
    VkPipeline cull_pipe_ = VK_NULL_HANDLE;
    FormatCache<Pipes> pipes_;
    std::uint32_t cull_groups_ = 0;
    // For verify mode.
    std::vector<stress::Instance> ref_instances_;
    std::vector<stress::MeshMode> ref_modes_;
    stress::CullParams last_params_;
    StressStats stats_;

    // Sun shadows.
    std::unique_ptr<StressSunMaps> sun_maps_;
    bool sun_failed_ = false;  // the maps could not be made: not tried again
    bool sun_active_ = false;
    bool sun_redraw_ = false;
    bool sun_trees_ = false;
    stress::SunFilter sun_filter_ = stress::SunFilter::Full;
    bool settled_ = false;
    std::optional<stress::SunMaps> frozen_;
    stress::SunMaps sun_;  // the maps' levels as drawn
    std::vector<VkDrawIndexedIndirectCommand> instanced_commands_;
    double caster_z_min_ = 0.0;
    double caster_z_max_ = 0.0;
    // For verify mode: the casters the CPU counts, by slot.
    std::array<std::optional<StressSunMaps::Counts>, kFramesInFlight> expected_casters_{};
};

}  // namespace viper::render
