#include "material_table.hpp"

#include "context.hpp"

#include <viper/core/log.hpp>

#include <algorithm>
#include <cstring>
#include <iterator>

namespace viper::render {

MaterialTable::MaterialTable(Gpu& gpu) : gpu_(gpu) {
    if (!gpu_.bindless()) {
        VIPER_LOG_ERROR("render", "the GPU lacks descriptor indexing (bindless material table)");
        return;
    }
    const VkDevice d = gpu_.device();
    VkPhysicalDeviceDescriptorIndexingProperties ip{};
    ip.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_DESCRIPTOR_INDEXING_PROPERTIES;
    VkPhysicalDeviceProperties2 p2{};
    p2.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_PROPERTIES_2;
    p2.pNext = &ip;
    vkGetPhysicalDeviceProperties2(gpu_.physical(), &p2);
    texture_capacity_ = std::min({kTextureSlots, ip.maxDescriptorSetUpdateAfterBindSampledImages,
                                  ip.maxPerStageDescriptorUpdateAfterBindSampledImages - 16U});

    // Fixed samplers (VIPER_SAMPLER_*).
    VkSamplerCreateInfo sci{};
    sci.sType = VK_STRUCTURE_TYPE_SAMPLER_CREATE_INFO;
    sci.magFilter = VK_FILTER_LINEAR;
    sci.minFilter = VK_FILTER_LINEAR;
    sci.mipmapMode = VK_SAMPLER_MIPMAP_MODE_LINEAR;
    sci.maxLod = VK_LOD_CLAMP_NONE;
    const auto add_sampler = [&](VkSamplerAddressMode mode, bool aniso) {
        sci.addressModeU = mode;
        sci.addressModeV = mode;
        sci.addressModeW = mode;
        sci.anisotropyEnable = aniso && gpu_.anisotropy() ? VK_TRUE : VK_FALSE;
        sci.maxAnisotropy = sci.anisotropyEnable == VK_TRUE
                                ? std::min(8.0F, gpu_.limits().maxSamplerAnisotropy)
                                : 1.0F;
        VkSampler s = VK_NULL_HANDLE;
        const bool made =
            vk_ok(vkCreateSampler(d, &sci, nullptr, &s), "vkCreateSampler (materials)");
        samplers_.push_back(s);
        return made;
    };
    bool made = add_sampler(VK_SAMPLER_ADDRESS_MODE_REPEAT, true);
    made = add_sampler(VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE, false) && made;
    sci.magFilter = VK_FILTER_NEAREST;
    sci.minFilter = VK_FILTER_NEAREST;
    sci.mipmapMode = VK_SAMPLER_MIPMAP_MODE_NEAREST;
    made = add_sampler(VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE, false) && made;
    if (!made || samplers_.size() != VIPER_SAMPLER_COUNT) {
        return;
    }

    VkDescriptorSetLayoutBinding b[3]{};
    b[0].binding = 0;
    b[0].descriptorType = VK_DESCRIPTOR_TYPE_SAMPLED_IMAGE;
    b[0].descriptorCount = texture_capacity_;
    b[0].stageFlags = VK_SHADER_STAGE_ALL;
    b[1].binding = 1;
    b[1].descriptorType = VK_DESCRIPTOR_TYPE_SAMPLER;
    b[1].descriptorCount = VIPER_SAMPLER_COUNT;
    b[1].stageFlags = VK_SHADER_STAGE_ALL;
    b[1].pImmutableSamplers = samplers_.data();
    b[2].binding = 2;
    b[2].descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
    b[2].descriptorCount = 1;
    b[2].stageFlags = VK_SHADER_STAGE_ALL;
    const VkDescriptorBindingFlags flags[3] = {
        VK_DESCRIPTOR_BINDING_PARTIALLY_BOUND_BIT | VK_DESCRIPTOR_BINDING_UPDATE_AFTER_BIND_BIT, 0,
        0};
    VkDescriptorSetLayoutBindingFlagsCreateInfo fi{};
    fi.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_BINDING_FLAGS_CREATE_INFO;
    fi.bindingCount = 3;
    fi.pBindingFlags = flags;
    VkDescriptorSetLayoutCreateInfo li{};
    li.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO;
    li.pNext = &fi;
    li.flags = VK_DESCRIPTOR_SET_LAYOUT_CREATE_UPDATE_AFTER_BIND_POOL_BIT;
    li.bindingCount = 3;
    li.pBindings = b;
    if (!vk_ok(vkCreateDescriptorSetLayout(d, &li, nullptr, &layout_),
               "vkCreateDescriptorSetLayout (materials)")) {
        return;
    }

    const VkDescriptorPoolSize sizes[] = {
        {VK_DESCRIPTOR_TYPE_SAMPLED_IMAGE, texture_capacity_},
        {VK_DESCRIPTOR_TYPE_SAMPLER, VIPER_SAMPLER_COUNT},
        {VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 1},
    };
    VkDescriptorPoolCreateInfo pi{};
    pi.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO;
    pi.flags = VK_DESCRIPTOR_POOL_CREATE_UPDATE_AFTER_BIND_BIT;
    pi.maxSets = 1;
    pi.poolSizeCount = static_cast<std::uint32_t>(std::size(sizes));
    pi.pPoolSizes = sizes;
    if (!vk_ok(vkCreateDescriptorPool(d, &pi, nullptr, &pool_),
               "vkCreateDescriptorPool (materials)")) {
        return;
    }
    VkDescriptorSetAllocateInfo ai{};
    ai.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO;
    ai.descriptorPool = pool_;
    ai.descriptorSetCount = 1;
    ai.pSetLayouts = &layout_;
    if (!vk_ok(vkAllocateDescriptorSets(d, &ai, &set_), "vkAllocateDescriptorSets (materials)")) {
        return;
    }

    records_ = gpu_.create_buffer(sizeof(gpu::Material) * kMaterials,
                                  VK_BUFFER_USAGE_STORAGE_BUFFER_BIT, true, "material records");
    if (records_.buffer == VK_NULL_HANDLE || records_.mapped == nullptr) {
        return;
    }
    std::memset(records_.mapped, 0, records_.size);
    DescriptorWriter().buffer(2, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, records_).write(d, set_);

    // Popped from the back: slot 0 first.
    for (std::uint32_t i = texture_capacity_; i > 0; --i) {
        free_->textures.push_back(i - 1);
    }
    for (std::uint32_t i = kMaterials; i > 0; --i) {
        free_->materials.push_back(i - 1);
    }
    VIPER_LOG_INFO("render", "material table: {} texture slots, {} materials", texture_capacity_,
                   kMaterials);
    ok_ = true;
}

MaterialTable::~MaterialTable() {
    const VkDevice d = gpu_.device();
    gpu_.destroy(records_);
    if (pool_ != VK_NULL_HANDLE) {
        vkDestroyDescriptorPool(d, pool_, nullptr);
    }
    destroy_layout(d, layout_);
    for (VkSampler s : samplers_) {
        if (s != VK_NULL_HANDLE) {
            vkDestroySampler(d, s, nullptr);
        }
    }
}

std::uint32_t MaterialTable::add_texture(VkImageView view) {
    if (!ok_ || free_->textures.empty() || view == VK_NULL_HANDLE) {
        return kNone;
    }
    const std::uint32_t slot = free_->textures.back();
    free_->textures.pop_back();
    VkDescriptorImageInfo ii{};
    ii.imageView = view;
    ii.imageLayout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
    VkWriteDescriptorSet w{};
    w.sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
    w.dstSet = set_;
    w.dstBinding = 0;
    w.dstArrayElement = slot;
    w.descriptorCount = 1;
    w.descriptorType = VK_DESCRIPTOR_TYPE_SAMPLED_IMAGE;
    w.pImageInfo = &ii;
    vkUpdateDescriptorSets(gpu_.device(), 1, &w, 0, nullptr);
    return slot;
}

void MaterialTable::remove_texture(std::uint32_t slot) {
    if (slot >= texture_capacity_) {
        return;
    }
    // The slot keeps its (partially bound) descriptor until reused.
    gpu_.defer([lists = free_, slot] { lists->textures.push_back(slot); });
}

std::uint32_t MaterialTable::add_material(const gpu::Material& m) {
    if (!ok_ || free_->materials.empty()) {
        return kNone;
    }
    const std::uint32_t index = free_->materials.back();
    free_->materials.pop_back();
    std::memcpy(static_cast<gpu::Material*>(records_.mapped) + index, &m, sizeof(m));
    return index;
}

void MaterialTable::remove_material(std::uint32_t index) {
    if (index >= kMaterials) {
        return;
    }
    gpu_.defer([lists = free_, index] { lists->materials.push_back(index); });
}

}  // namespace viper::render
