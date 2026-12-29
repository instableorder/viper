#include "context.hpp"

#include "material_table.hpp"

#include <viper/core/log.hpp>

#include <iterator>

namespace viper::render {

bool vk_ok(VkResult r, std::string_view what) {
    if (r != VK_SUCCESS) {
        VIPER_LOG_ERROR("render", "{}: {}", what, platform::vk_result_name(r));
        return false;
    }
    return true;
}

VkSampleCountFlagBits supported_samples(const Gpu& gpu, std::uint32_t wanted) {
    const VkSampleCountFlags have =
        gpu.limits().framebufferColorSampleCounts & gpu.limits().framebufferDepthSampleCounts;
    for (std::uint32_t s = 8; s > 1; s /= 2) {
        if (s <= wanted && (have & s) != 0) {
            return static_cast<VkSampleCountFlagBits>(s);
        }
    }
    return VK_SAMPLE_COUNT_1_BIT;
}

RenderContext::RenderContext(Gpu& gpu) : gpu_(gpu) {
    const BindingDesc frame[] = {
        {kFrameUniforms, VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER, VK_SHADER_STAGE_ALL},
        {kTransmittanceLut, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, VK_SHADER_STAGE_ALL},
        {kMultiscatterLut, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, VK_SHADER_STAGE_ALL},
        {kSkyviewLut, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, VK_SHADER_STAGE_ALL},
        {kAerialLut, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, VK_SHADER_STAGE_ALL},
        {kExposureBuffer, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, VK_SHADER_STAGE_ALL},
        {kSkyIrradianceBuffer, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, VK_SHADER_STAGE_ALL},
        {kSunMaps, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, VK_SHADER_STAGE_FRAGMENT_BIT},
        {kSunShadowBuffer, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, VK_SHADER_STAGE_FRAGMENT_BIT},
        {kCloudShade, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, VK_SHADER_STAGE_FRAGMENT_BIT},
        {kAirPlaces, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER,
         VK_SHADER_STAGE_COMPUTE_BIT | VK_SHADER_STAGE_FRAGMENT_BIT},
    };
    frame_layout_ = create_set_layout(gpu_, frame);

    // Room for the frame sets and every module's own sets, with spare.
    // Views come and go (their frame sets and target sets are freed).
    const VkDescriptorPoolSize sizes[] = {
        {VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER, 64},
        {VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 512},
        {VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 288},
        {VK_DESCRIPTOR_TYPE_STORAGE_IMAGE, 16},
    };
    VkDescriptorPoolCreateInfo dpi{};
    dpi.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO;
    dpi.flags = VK_DESCRIPTOR_POOL_CREATE_FREE_DESCRIPTOR_SET_BIT;
    dpi.maxSets = 144;
    dpi.poolSizeCount = static_cast<std::uint32_t>(std::size(sizes));
    dpi.pPoolSizes = sizes;
    const bool pool =
        vk_ok(vkCreateDescriptorPool(device(), &dpi, nullptr, &pool_), "vkCreateDescriptorPool");

    VkSamplerCreateInfo sci{};
    sci.sType = VK_STRUCTURE_TYPE_SAMPLER_CREATE_INFO;
    sci.magFilter = VK_FILTER_LINEAR;
    sci.minFilter = VK_FILTER_LINEAR;
    sci.mipmapMode = VK_SAMPLER_MIPMAP_MODE_LINEAR;
    sci.addressModeU = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
    sci.addressModeV = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
    sci.addressModeW = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
    sci.maxLod = VK_LOD_CLAMP_NONE;
    const bool sampler =
        vk_ok(vkCreateSampler(device(), &sci, nullptr, &linear_clamp_), "vkCreateSampler");
    materials_ = std::make_unique<MaterialTable>(gpu_);
    ok_ = pool && sampler && frame_layout_ != VK_NULL_HANDLE && materials_->ok();
}

RenderContext::~RenderContext() {
    // The renderer has waited for the device: run what was deferred now,
    // while the pool its descriptor sets came from still exists.
    gpu_.flush_deferred();
    materials_.reset();
    const VkDevice d = device();
    if (linear_clamp_ != VK_NULL_HANDLE) {
        vkDestroySampler(d, linear_clamp_, nullptr);
    }
    if (pool_ != VK_NULL_HANDLE) {
        vkDestroyDescriptorPool(d, pool_, nullptr);
    }
    destroy_layout(d, frame_layout_);
}

VkDescriptorSet RenderContext::allocate(VkDescriptorSetLayout layout) {
    VkDescriptorSetAllocateInfo ai{};
    ai.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO;
    ai.descriptorPool = pool_;
    ai.descriptorSetCount = 1;
    ai.pSetLayouts = &layout;
    VkDescriptorSet set = VK_NULL_HANDLE;
    if (!vk_ok(vkAllocateDescriptorSets(device(), &ai, &set), "vkAllocateDescriptorSets")) {
        return VK_NULL_HANDLE;
    }
    return set;
}

void RenderContext::free_later(VkDescriptorSet& set) {
    if (set != VK_NULL_HANDLE) {
        gpu_.defer([d = device(), pool = pool_, s = set]() mutable {
            vkFreeDescriptorSets(d, pool, 1, &s);
        });
        set = VK_NULL_HANDLE;
    }
}

VkPipelineLayout RenderContext::pipeline_layout(VkDescriptorSetLayout feature, bool materials) {
    // Set numbers are fixed (shaders name them): the material table needs a
    // set 1, so a feature without its own set cannot ask for it.
    if (materials && feature == VK_NULL_HANDLE) {
        VIPER_LOG_ERROR("render", "pipeline layout: the material table needs a feature set");
        return VK_NULL_HANDLE;
    }
    const VkDescriptorSetLayout sets[] = {frame_layout_, feature, materials_->layout()};
    const std::uint32_t count = materials ? 3U : (feature != VK_NULL_HANDLE ? 2U : 1U);
    return create_pipeline_layout(gpu_, {sets, count}, kPushBytes);
}

void destroy_pipeline(VkDevice d, VkPipeline& p) {
    if (p != VK_NULL_HANDLE) {
        vkDestroyPipeline(d, p, nullptr);
        p = VK_NULL_HANDLE;
    }
}

void destroy_layout(VkDevice d, VkPipelineLayout& l) {
    if (l != VK_NULL_HANDLE) {
        vkDestroyPipelineLayout(d, l, nullptr);
        l = VK_NULL_HANDLE;
    }
}

void destroy_layout(VkDevice d, VkDescriptorSetLayout& l) {
    if (l != VK_NULL_HANDLE) {
        vkDestroyDescriptorSetLayout(d, l, nullptr);
        l = VK_NULL_HANDLE;
    }
}

}  // namespace viper::render
