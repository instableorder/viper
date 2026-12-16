// The bindless material table: one descriptor set, shared by every pass that
// draws surfaces, holding
//   binding 0: up to kTextureSlots sampled images (texture2D[], partially
//              bound, written while frames that use the set are in flight);
//   binding 1: the fixed samplers (immutable, VIPER_SAMPLER_*);
//   binding 2: the material records (gpu::Material, std430 storage buffer).
// A draw names a material by its index; the material names its textures by
// slot. Shaders include materials.glsl. The set is bound as set 2, after the
// frame set and the feature's own set (RenderContext::pipeline_layout).
//
// Slots and records are freed kFramesInFlight frames after remove_*(), so a
// frame in flight never sees one reused under it, and a new slot is written
// before any frame can reference it: no frame waits.
#pragma once

#include "shader_types.hpp"

#include <viper/render/gpu.hpp>

#include <cstdint>
#include <memory>
#include <vector>

namespace viper::render {

class MaterialTable {
public:
    static constexpr std::uint32_t kTextureSlots = 4096;
    static constexpr std::uint32_t kMaterials = 1024;
    static constexpr std::uint32_t kNone = UINT32_MAX;

    // Needs descriptor indexing (VulkanDevice::bindless); logs and stays
    // !ok() without it.
    explicit MaterialTable(Gpu& gpu);
    MaterialTable(const MaterialTable&) = delete;
    MaterialTable& operator=(const MaterialTable&) = delete;
    MaterialTable(MaterialTable&&) = delete;
    MaterialTable& operator=(MaterialTable&&) = delete;
    ~MaterialTable();

    [[nodiscard]] bool ok() const noexcept { return ok_; }
    [[nodiscard]] VkDescriptorSetLayout layout() const noexcept { return layout_; }
    [[nodiscard]] VkDescriptorSet set() const noexcept { return set_; }

    // A sampled 2D image view (SHADER_READ_ONLY_OPTIMAL) in a free slot;
    // kNone when the table is full. The view must outlive the slot.
    [[nodiscard]] std::uint32_t add_texture(VkImageView view);
    void remove_texture(std::uint32_t slot);
    // A material record; kNone when the table is full. Texture fields hold
    // slots from add_texture (or -1).
    [[nodiscard]] std::uint32_t add_material(const gpu::Material& m);
    void remove_material(std::uint32_t index);

    [[nodiscard]] std::uint32_t textures_used() const noexcept {
        return texture_capacity_ - static_cast<std::uint32_t>(free_->textures.size());
    }
    [[nodiscard]] std::uint32_t materials_used() const noexcept {
        return kMaterials - static_cast<std::uint32_t>(free_->materials.size());
    }

private:
    Gpu& gpu_;
    bool ok_ = false;
    std::uint32_t texture_capacity_ = 0;
    VkDescriptorSetLayout layout_ = VK_NULL_HANDLE;
    VkDescriptorPool pool_ = VK_NULL_HANDLE;
    VkDescriptorSet set_ = VK_NULL_HANDLE;
    std::vector<VkSampler> samplers_;
    Buffer records_;
    // Popped from the back: low slots first. Shared with the deferred frees,
    // which may run after the table is gone (Gpu teardown).
    struct FreeLists {
        std::vector<std::uint32_t> textures;
        std::vector<std::uint32_t> materials;
    };
    std::shared_ptr<FreeLists> free_ = std::make_shared<FreeLists>();
};

}  // namespace viper::render
