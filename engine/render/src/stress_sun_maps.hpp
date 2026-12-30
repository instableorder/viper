// The stress scene's sun maps on the GPU (DR-56): a depth image array, one
// layer per level, and per level a cull of the casters (stress_cull.comp built
// with SUN_CASTERS, into commands, counter and visible list of its own) and one
// depth-only draw. The maths is stress_shadow.hpp. Owned by StressPass, made
// when shadows are first switched on.
#pragma once

#include "context.hpp"
#include "feature.hpp"
#include "shader_types.hpp"

#include <viper/render/stress_shadow.hpp>

#include <array>
#include <cstdint>
#include <span>
#include <vector>

namespace viper::render {

// What StressPass holds that the casters are culled from and drawn with.
struct StressGeometry {
    Buffer* vertices = nullptr;
    Buffer* vertex_instances = nullptr;  // of each vertex of a block
    Buffer* indices = nullptr;
    Buffer* instances = nullptr;
    Buffer* meshes = nullptr;
    Buffer* materials = nullptr;
    std::uint32_t block_total = 0;
    std::uint32_t instanced_total = 0;
    std::uint32_t cull_groups = 0;
    std::span<const VkDrawIndexedIndirectCommand> instanced_commands;  // instance count 0
    std::span<const std::int32_t> instanced_list_base;
    VkDescriptorSetLayout set_layout = VK_NULL_HANDLE;  // the stress set's
    VkPipelineLayout layout = VK_NULL_HANDLE;
    bool count_draw = false;
};

class StressSunMaps {
public:
    explicit StressSunMaps(RenderContext& ctx) : ctx_(ctx) {}
    StressSunMaps(const StressSunMaps&) = delete;
    StressSunMaps& operator=(const StressSunMaps&) = delete;
    StressSunMaps(StressSunMaps&&) = delete;
    StressSunMaps& operator=(StressSunMaps&&) = delete;
    ~StressSunMaps();

    // False (logged) if the GPU cannot take the maps.
    [[nodiscard]] bool create(const StressGeometry& geometry, std::uint32_t size,
                              std::uint32_t levels);
    [[nodiscard]] std::uint32_t size() const noexcept { return size_; }
    [[nodiscard]] std::uint32_t levels() const noexcept { return levels_; }
    [[nodiscard]] bool d32() const noexcept { return depth_.format == VK_FORMAT_D32_SFLOAT; }

    // What receivers read this frame.
    void set_receiver(std::uint32_t slot, const stress::SunReceiver& receiver);
    // Bindings 7 and 8 of a frame set of this frame slot (the set must not be in use).
    void write_frame_set(VkDescriptorSet set, std::uint32_t slot) const;
    [[nodiscard]] Image& image() noexcept { return depth_; }

    // Cull and draw levels [maps.first, maps.count) of `maps`.
    void add_passes(PrepareContext& ctx, const stress::SunMaps& maps, bool trees,
                    const stress::CullParams* view);

    // Casters of each level that `slot` culled last; false if it culled none.
    struct Counts {
        std::array<std::uint32_t, stress::kSunLevels> blocks{};  // of buildings
        std::array<std::uint32_t, stress::kSunLevels> trees{};
    };
    [[nodiscard]] bool read_back(std::uint32_t slot, Counts& out);

private:
    struct Level {
        Buffer commands, counters, visible;
        std::array<Buffer, kFramesInFlight> params{};
        std::array<VkDescriptorSet, kFramesInFlight> sets{};
        VkImageView view = VK_NULL_HANDLE;  // its layer
    };

    void draw_level(PassContext& pass, const Level& level, std::uint32_t slot,
                    const gpu::SunMapPush& push) const;

    RenderContext& ctx_;
    StressGeometry geo_;
    std::vector<VkDrawIndexedIndirectCommand> instanced_commands_;
    std::vector<std::int32_t> instanced_list_base_;
    std::uint32_t size_ = 0;
    std::uint32_t levels_ = 0;
    Image depth_;
    VkSampler sampler_ = VK_NULL_HANDLE;
    VkPipeline cull_pipe_ = VK_NULL_HANDLE;
    VkPipeline draw_pipe_ = VK_NULL_HANDLE;
    std::array<Level, stress::kSunLevels> level_{};
    std::array<Buffer, kFramesInFlight> receivers_{};
    std::array<Buffer, kFramesInFlight> readback_{};
    std::array<std::uint32_t, kFramesInFlight> culled_{};  // bit per level awaiting read_back
};

}  // namespace viper::render
