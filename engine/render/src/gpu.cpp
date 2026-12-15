#include <viper/core/log.hpp>
#include <viper/render/gpu.hpp>

#include <algorithm>
#include <string>

namespace viper::render {

Gpu::Gpu(platform::VulkanDevice& device) : dev_(device) {
    vkGetPhysicalDeviceMemoryProperties(dev_.physical(), &memory_);
    VkPhysicalDeviceProperties props{};
    vkGetPhysicalDeviceProperties(dev_.physical(), &props);
    limits_ = props.limits;
    std::uint32_t qn = 0;
    vkGetPhysicalDeviceQueueFamilyProperties(dev_.physical(), &qn, nullptr);
    std::vector<VkQueueFamilyProperties> qf(qn);
    vkGetPhysicalDeviceQueueFamilyProperties(dev_.physical(), &qn, qf.data());
    timestamps_ = dev_.queue_family() < qn && qf[dev_.queue_family()].timestampValidBits > 0 &&
                  limits_.timestampPeriod > 0.0F;
    VkCommandPoolCreateInfo pci{};
    pci.sType = VK_STRUCTURE_TYPE_COMMAND_POOL_CREATE_INFO;
    pci.flags = VK_COMMAND_POOL_CREATE_TRANSIENT_BIT;
    pci.queueFamilyIndex = dev_.queue_family();
    vkCreateCommandPool(dev_.device(), &pci, nullptr, &once_pool_);
}

Gpu::~Gpu() {
    if (once_pool_ != VK_NULL_HANDLE) {
        vkDestroyCommandPool(dev_.device(), once_pool_, nullptr);
    }
}

std::uint32_t Gpu::memory_type(std::uint32_t bits, VkMemoryPropertyFlags want) const {
    for (std::uint32_t i = 0; i < memory_.memoryTypeCount; ++i) {
        if ((bits & (1U << i)) != 0 && (memory_.memoryTypes[i].propertyFlags & want) == want) {
            return i;
        }
    }
    return UINT32_MAX;
}

void Gpu::set_name(VkObjectType type, std::uint64_t handle, std::string_view name) {
    if (vkSetDebugUtilsObjectNameEXT == nullptr || name.empty()) {
        return;
    }
    const std::string n{name};
    VkDebugUtilsObjectNameInfoEXT info{};
    info.sType = VK_STRUCTURE_TYPE_DEBUG_UTILS_OBJECT_NAME_INFO_EXT;
    info.objectType = type;
    info.objectHandle = handle;
    info.pObjectName = n.c_str();
    vkSetDebugUtilsObjectNameEXT(dev_.device(), &info);
}

Buffer Gpu::create_buffer(VkDeviceSize size, VkBufferUsageFlags usage, bool host_visible,
                          std::string_view name) {
    Buffer b;
    VkBufferCreateInfo ci{};
    ci.sType = VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO;
    ci.size = size;
    ci.usage = usage;
    ci.sharingMode = VK_SHARING_MODE_EXCLUSIVE;
    if (vkCreateBuffer(device(), &ci, nullptr, &b.buffer) != VK_SUCCESS) {
        VIPER_LOG_ERROR("render", "cannot create buffer {} ({} bytes)", name, size);
        return {};
    }
    VkMemoryRequirements req{};
    vkGetBufferMemoryRequirements(device(), b.buffer, &req);
    const VkMemoryPropertyFlags want =
        host_visible ? VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT
                     : VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT;
    VkMemoryAllocateInfo ai{};
    ai.sType = VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO;
    ai.allocationSize = req.size;
    ai.memoryTypeIndex = memory_type(req.memoryTypeBits, want);
    if (ai.memoryTypeIndex == UINT32_MAX ||
        vkAllocateMemory(device(), &ai, nullptr, &b.memory) != VK_SUCCESS) {
        VIPER_LOG_ERROR("render", "cannot allocate {} bytes for buffer {}", req.size, name);
        vkDestroyBuffer(device(), b.buffer, nullptr);
        return {};
    }
    vkBindBufferMemory(device(), b.buffer, b.memory, 0);
    if (host_visible) {
        vkMapMemory(device(), b.memory, 0, VK_WHOLE_SIZE, 0, &b.mapped);
    } else {
        allocated_ += req.size;
    }
    b.size = size;
    set_name(VK_OBJECT_TYPE_BUFFER, reinterpret_cast<std::uint64_t>(b.buffer), name);
    return b;
}

void Gpu::destroy(Buffer& b) {
    if (b.buffer != VK_NULL_HANDLE) {
        vkDestroyBuffer(device(), b.buffer, nullptr);
    }
    if (b.memory != VK_NULL_HANDLE) {
        if (b.mapped == nullptr) {
            allocated_ -= std::min<std::uint64_t>(allocated_, b.size);
        }
        vkFreeMemory(device(), b.memory, nullptr);
    }
    b = {};
}

Image Gpu::create_image(const ImageDesc& d, std::string_view name) {
    Image img;
    VkImageCreateInfo ci{};
    ci.sType = VK_STRUCTURE_TYPE_IMAGE_CREATE_INFO;
    ci.imageType = d.type;
    ci.format = d.format;
    ci.extent = d.extent;
    ci.mipLevels = d.mips;
    ci.arrayLayers = d.layers;
    ci.samples = VK_SAMPLE_COUNT_1_BIT;
    ci.tiling = VK_IMAGE_TILING_OPTIMAL;
    ci.usage = d.usage;
    ci.sharingMode = VK_SHARING_MODE_EXCLUSIVE;
    ci.initialLayout = VK_IMAGE_LAYOUT_UNDEFINED;
    if (vkCreateImage(device(), &ci, nullptr, &img.image) != VK_SUCCESS) {
        VIPER_LOG_ERROR("render", "cannot create image {}", name);
        return {};
    }
    VkMemoryRequirements req{};
    vkGetImageMemoryRequirements(device(), img.image, &req);
    VkMemoryAllocateInfo ai{};
    ai.sType = VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO;
    ai.allocationSize = req.size;
    ai.memoryTypeIndex = memory_type(req.memoryTypeBits, VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT);
    if (ai.memoryTypeIndex == UINT32_MAX ||
        vkAllocateMemory(device(), &ai, nullptr, &img.memory) != VK_SUCCESS) {
        VIPER_LOG_ERROR("render", "cannot allocate {} bytes for image {}", req.size, name);
        vkDestroyImage(device(), img.image, nullptr);
        return {};
    }
    allocated_ += req.size;
    img.bytes = req.size;
    vkBindImageMemory(device(), img.image, img.memory, 0);
    img.format = d.format;
    img.extent = d.extent;
    img.layers = d.layers;
    img.mips = d.mips;
    img.aspect = d.aspect;

    VkImageViewCreateInfo vi{};
    vi.sType = VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO;
    vi.image = img.image;
    vi.viewType = d.view_type;
    vi.format = d.format;
    vi.subresourceRange = {d.aspect, 0, d.mips, 0, d.layers};
    vkCreateImageView(device(), &vi, nullptr, &img.view);
    set_name(VK_OBJECT_TYPE_IMAGE, reinterpret_cast<std::uint64_t>(img.image), name);
    return img;
}

void Gpu::destroy(Image& img) {
    if (img.owned) {
        if (img.view != VK_NULL_HANDLE) {
            vkDestroyImageView(device(), img.view, nullptr);
        }
        if (img.image != VK_NULL_HANDLE) {
            vkDestroyImage(device(), img.image, nullptr);
        }
        if (img.memory != VK_NULL_HANDLE) {
            vkFreeMemory(device(), img.memory, nullptr);
            allocated_ -= std::min<std::uint64_t>(allocated_, img.bytes);
        }
    }
    img = {};
}

VkImageView Gpu::create_view(const Image& image, VkImageViewType type, std::uint32_t base_layer,
                             std::uint32_t layers, std::uint32_t base_mip, std::uint32_t mips) {
    VkImageViewCreateInfo vi{};
    vi.sType = VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO;
    vi.image = image.image;
    vi.viewType = type;
    vi.format = image.format;
    vi.subresourceRange = {image.aspect, base_mip, mips, base_layer, layers};
    VkImageView view = VK_NULL_HANDLE;
    vkCreateImageView(device(), &vi, nullptr, &view);
    return view;
}

VkShaderModule Gpu::shader_module(std::string_view name) {
    const std::span<const std::uint32_t> words = shader(name);
    if (words.empty()) {
        VIPER_LOG_ERROR("render", "no shader named {}", name);
        return VK_NULL_HANDLE;
    }
    VkShaderModuleCreateInfo ci{};
    ci.sType = VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO;
    ci.codeSize = words.size_bytes();
    ci.pCode = words.data();
    VkShaderModule m = VK_NULL_HANDLE;
    if (vkCreateShaderModule(device(), &ci, nullptr, &m) != VK_SUCCESS) {
        VIPER_LOG_ERROR("render", "cannot create shader module {}", name);
    }
    return m;
}

VkCommandBuffer Gpu::begin_once() {
    VkCommandBufferAllocateInfo ai{};
    ai.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO;
    ai.commandPool = once_pool_;
    ai.level = VK_COMMAND_BUFFER_LEVEL_PRIMARY;
    ai.commandBufferCount = 1;
    VkCommandBuffer cmd = VK_NULL_HANDLE;
    vkAllocateCommandBuffers(device(), &ai, &cmd);
    VkCommandBufferBeginInfo bi{};
    bi.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO;
    bi.flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT;
    vkBeginCommandBuffer(cmd, &bi);
    return cmd;
}

void Gpu::end_once(VkCommandBuffer cmd) {
    vkEndCommandBuffer(cmd);
    VkCommandBufferSubmitInfo cbi{};
    cbi.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_SUBMIT_INFO;
    cbi.commandBuffer = cmd;
    VkSubmitInfo2 si{};
    si.sType = VK_STRUCTURE_TYPE_SUBMIT_INFO_2;
    si.commandBufferInfoCount = 1;
    si.pCommandBufferInfos = &cbi;
    VkFenceCreateInfo fci{};
    fci.sType = VK_STRUCTURE_TYPE_FENCE_CREATE_INFO;
    VkFence fence = VK_NULL_HANDLE;
    vkCreateFence(device(), &fci, nullptr, &fence);
    vkQueueSubmit2(queue(), 1, &si, fence);
    vkWaitForFences(device(), 1, &fence, VK_TRUE, UINT64_MAX);
    vkDestroyFence(device(), fence, nullptr);
    vkFreeCommandBuffers(device(), once_pool_, 1, &cmd);
}

void image_barrier(VkCommandBuffer cmd, VkImage image, VkImageAspectFlags aspect,
                   VkImageLayout from, VkImageLayout to, VkPipelineStageFlags2 src_stage,
                   VkAccessFlags2 src_access, VkPipelineStageFlags2 dst_stage,
                   VkAccessFlags2 dst_access, std::uint32_t base_layer, std::uint32_t layers,
                   std::uint32_t base_mip, std::uint32_t mips) {
    VkImageMemoryBarrier2 b{};
    b.sType = VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER_2;
    b.srcStageMask = src_stage;
    b.srcAccessMask = src_access;
    b.dstStageMask = dst_stage;
    b.dstAccessMask = dst_access;
    b.oldLayout = from;
    b.newLayout = to;
    b.srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
    b.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
    b.image = image;
    b.subresourceRange = {aspect, base_mip, mips, base_layer, layers};
    VkDependencyInfo dep{};
    dep.sType = VK_STRUCTURE_TYPE_DEPENDENCY_INFO;
    dep.imageMemoryBarrierCount = 1;
    dep.pImageMemoryBarriers = &b;
    vkCmdPipelineBarrier2(cmd, &dep);
}

void transition(VkCommandBuffer cmd, Image& image, VkImageLayout layout,
                VkPipelineStageFlags2 stage, VkAccessFlags2 access) {
    image_barrier(
        cmd, image.image, image.aspect, image.layout, layout,
        image.stage == VK_PIPELINE_STAGE_2_NONE ? VK_PIPELINE_STAGE_2_TOP_OF_PIPE_BIT : image.stage,
        image.access, stage, access);
    image.layout = layout;
    image.stage = stage;
    image.access = access;
}

void memory_barrier(VkCommandBuffer cmd, VkPipelineStageFlags2 src_stage, VkAccessFlags2 src_access,
                    VkPipelineStageFlags2 dst_stage, VkAccessFlags2 dst_access) {
    VkMemoryBarrier2 b{};
    b.sType = VK_STRUCTURE_TYPE_MEMORY_BARRIER_2;
    b.srcStageMask = src_stage;
    b.srcAccessMask = src_access;
    b.dstStageMask = dst_stage;
    b.dstAccessMask = dst_access;
    VkDependencyInfo dep{};
    dep.sType = VK_STRUCTURE_TYPE_DEPENDENCY_INFO;
    dep.memoryBarrierCount = 1;
    dep.pMemoryBarriers = &b;
    vkCmdPipelineBarrier2(cmd, &dep);
}

VkPipeline create_graphics_pipeline(Gpu& gpu, const GraphicsPipelineDesc& d) {
    const VkShaderModule vs = gpu.shader_module(d.vertex);
    const VkShaderModule fs = gpu.shader_module(d.fragment);
    if (vs == VK_NULL_HANDLE || fs == VK_NULL_HANDLE) {
        return VK_NULL_HANDLE;
    }
    VkPipelineShaderStageCreateInfo stages[2]{};
    stages[0].sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO;
    stages[0].stage = VK_SHADER_STAGE_VERTEX_BIT;
    stages[0].module = vs;
    stages[0].pName = "main";
    stages[1].sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO;
    stages[1].stage = VK_SHADER_STAGE_FRAGMENT_BIT;
    stages[1].module = fs;
    stages[1].pName = "main";

    VkPipelineVertexInputStateCreateInfo vin{};
    vin.sType = VK_STRUCTURE_TYPE_PIPELINE_VERTEX_INPUT_STATE_CREATE_INFO;
    vin.vertexBindingDescriptionCount = static_cast<std::uint32_t>(d.bindings.size());
    vin.pVertexBindingDescriptions = d.bindings.data();
    vin.vertexAttributeDescriptionCount = static_cast<std::uint32_t>(d.attributes.size());
    vin.pVertexAttributeDescriptions = d.attributes.data();

    VkPipelineInputAssemblyStateCreateInfo ia{};
    ia.sType = VK_STRUCTURE_TYPE_PIPELINE_INPUT_ASSEMBLY_STATE_CREATE_INFO;
    ia.topology = d.topology;

    VkPipelineViewportStateCreateInfo vp{};
    vp.sType = VK_STRUCTURE_TYPE_PIPELINE_VIEWPORT_STATE_CREATE_INFO;
    vp.viewportCount = 1;
    vp.scissorCount = 1;

    VkPipelineRasterizationStateCreateInfo rs{};
    rs.sType = VK_STRUCTURE_TYPE_PIPELINE_RASTERIZATION_STATE_CREATE_INFO;
    rs.polygonMode = VK_POLYGON_MODE_FILL;
    rs.cullMode = d.cull;
    rs.frontFace = d.front;
    rs.lineWidth = 1.0F;

    VkPipelineMultisampleStateCreateInfo ms{};
    ms.sType = VK_STRUCTURE_TYPE_PIPELINE_MULTISAMPLE_STATE_CREATE_INFO;
    ms.rasterizationSamples = VK_SAMPLE_COUNT_1_BIT;

    VkPipelineDepthStencilStateCreateInfo ds{};
    ds.sType = VK_STRUCTURE_TYPE_PIPELINE_DEPTH_STENCIL_STATE_CREATE_INFO;
    ds.depthTestEnable = d.depth_test ? VK_TRUE : VK_FALSE;
    ds.depthWriteEnable = d.depth_write ? VK_TRUE : VK_FALSE;
    ds.depthCompareOp = d.depth_compare;

    std::vector<VkPipelineColorBlendAttachmentState> blends(d.color_formats.size());
    for (VkPipelineColorBlendAttachmentState& b : blends) {
        b.colorWriteMask = VK_COLOR_COMPONENT_R_BIT | VK_COLOR_COMPONENT_G_BIT |
                           VK_COLOR_COMPONENT_B_BIT | VK_COLOR_COMPONENT_A_BIT;
        if (d.blend == GraphicsPipelineDesc::Blend::Alpha) {
            b.blendEnable = VK_TRUE;
            b.srcColorBlendFactor = VK_BLEND_FACTOR_SRC_ALPHA;
            b.dstColorBlendFactor = VK_BLEND_FACTOR_ONE_MINUS_SRC_ALPHA;
            b.colorBlendOp = VK_BLEND_OP_ADD;
            b.srcAlphaBlendFactor = VK_BLEND_FACTOR_ONE;
            b.dstAlphaBlendFactor = VK_BLEND_FACTOR_ONE_MINUS_SRC_ALPHA;
            b.alphaBlendOp = VK_BLEND_OP_ADD;
        } else if (d.blend == GraphicsPipelineDesc::Blend::Additive) {
            b.blendEnable = VK_TRUE;
            b.srcColorBlendFactor = VK_BLEND_FACTOR_SRC_ALPHA;
            b.dstColorBlendFactor = VK_BLEND_FACTOR_ONE;
            b.colorBlendOp = VK_BLEND_OP_ADD;
            b.srcAlphaBlendFactor = VK_BLEND_FACTOR_ZERO;
            b.dstAlphaBlendFactor = VK_BLEND_FACTOR_ONE;
            b.alphaBlendOp = VK_BLEND_OP_ADD;
        }
    }
    VkPipelineColorBlendStateCreateInfo cb{};
    cb.sType = VK_STRUCTURE_TYPE_PIPELINE_COLOR_BLEND_STATE_CREATE_INFO;
    cb.attachmentCount = static_cast<std::uint32_t>(blends.size());
    cb.pAttachments = blends.data();

    const VkDynamicState dyn_states[] = {VK_DYNAMIC_STATE_VIEWPORT, VK_DYNAMIC_STATE_SCISSOR};
    VkPipelineDynamicStateCreateInfo dyn{};
    dyn.sType = VK_STRUCTURE_TYPE_PIPELINE_DYNAMIC_STATE_CREATE_INFO;
    dyn.dynamicStateCount = 2;
    dyn.pDynamicStates = dyn_states;

    VkPipelineRenderingCreateInfo rci{};
    rci.sType = VK_STRUCTURE_TYPE_PIPELINE_RENDERING_CREATE_INFO;
    rci.viewMask = d.view_mask;
    rci.colorAttachmentCount = static_cast<std::uint32_t>(d.color_formats.size());
    rci.pColorAttachmentFormats = d.color_formats.data();
    rci.depthAttachmentFormat = d.depth_format;

    VkGraphicsPipelineCreateInfo ci{};
    ci.sType = VK_STRUCTURE_TYPE_GRAPHICS_PIPELINE_CREATE_INFO;
    ci.pNext = &rci;
    ci.stageCount = 2;
    ci.pStages = stages;
    ci.pVertexInputState = &vin;
    ci.pInputAssemblyState = &ia;
    ci.pViewportState = &vp;
    ci.pRasterizationState = &rs;
    ci.pMultisampleState = &ms;
    ci.pDepthStencilState = &ds;
    ci.pColorBlendState = &cb;
    ci.pDynamicState = &dyn;
    ci.layout = d.layout;
    VkPipeline p = VK_NULL_HANDLE;
    if (vkCreateGraphicsPipelines(gpu.device(), VK_NULL_HANDLE, 1, &ci, nullptr, &p) !=
        VK_SUCCESS) {
        VIPER_LOG_ERROR("render", "cannot create pipeline {} / {}", d.vertex, d.fragment);
        p = VK_NULL_HANDLE;
    }
    vkDestroyShaderModule(gpu.device(), vs, nullptr);
    vkDestroyShaderModule(gpu.device(), fs, nullptr);
    return p;
}

VkPipeline create_compute_pipeline(Gpu& gpu, std::string_view shader_name,
                                   VkPipelineLayout layout) {
    const VkShaderModule cs = gpu.shader_module(shader_name);
    if (cs == VK_NULL_HANDLE) {
        return VK_NULL_HANDLE;
    }
    VkComputePipelineCreateInfo ci{};
    ci.sType = VK_STRUCTURE_TYPE_COMPUTE_PIPELINE_CREATE_INFO;
    ci.stage.sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO;
    ci.stage.stage = VK_SHADER_STAGE_COMPUTE_BIT;
    ci.stage.module = cs;
    ci.stage.pName = "main";
    ci.layout = layout;
    VkPipeline p = VK_NULL_HANDLE;
    if (vkCreateComputePipelines(gpu.device(), VK_NULL_HANDLE, 1, &ci, nullptr, &p) != VK_SUCCESS) {
        VIPER_LOG_ERROR("render", "cannot create compute pipeline {}", shader_name);
        p = VK_NULL_HANDLE;
    }
    vkDestroyShaderModule(gpu.device(), cs, nullptr);
    return p;
}

VkDescriptorSetLayout create_set_layout(Gpu& gpu, std::span<const BindingDesc> bindings) {
    std::vector<VkDescriptorSetLayoutBinding> b(bindings.size());
    for (std::size_t i = 0; i < bindings.size(); ++i) {
        b[i].binding = bindings[i].binding;
        b[i].descriptorType = bindings[i].type;
        b[i].descriptorCount = 1;
        b[i].stageFlags = bindings[i].stages;
    }
    VkDescriptorSetLayoutCreateInfo ci{};
    ci.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO;
    ci.bindingCount = static_cast<std::uint32_t>(b.size());
    ci.pBindings = b.data();
    VkDescriptorSetLayout l = VK_NULL_HANDLE;
    vkCreateDescriptorSetLayout(gpu.device(), &ci, nullptr, &l);
    return l;
}

VkPipelineLayout create_pipeline_layout(Gpu& gpu, std::span<const VkDescriptorSetLayout> sets,
                                        std::uint32_t push_bytes) {
    VkPushConstantRange pc{};
    pc.stageFlags = VK_SHADER_STAGE_ALL;
    pc.size = push_bytes;
    VkPipelineLayoutCreateInfo ci{};
    ci.sType = VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO;
    ci.setLayoutCount = static_cast<std::uint32_t>(sets.size());
    ci.pSetLayouts = sets.data();
    ci.pushConstantRangeCount = push_bytes > 0 ? 1 : 0;
    ci.pPushConstantRanges = &pc;
    VkPipelineLayout l = VK_NULL_HANDLE;
    vkCreatePipelineLayout(gpu.device(), &ci, nullptr, &l);
    return l;
}

DescriptorWriter& DescriptorWriter::buffer(std::uint32_t binding, VkDescriptorType type,
                                           const Buffer& b, VkDeviceSize offset,
                                           VkDeviceSize range) {
    entries_.push_back({binding, type, {b.buffer, offset, range}, {}, false});
    return *this;
}

DescriptorWriter& DescriptorWriter::image(std::uint32_t binding, VkDescriptorType type,
                                          VkImageView view, VkImageLayout layout,
                                          VkSampler sampler) {
    entries_.push_back({binding, type, {}, {sampler, view, layout}, true});
    return *this;
}

void DescriptorWriter::write(VkDevice device, VkDescriptorSet set) {
    std::vector<VkWriteDescriptorSet> w(entries_.size());
    for (std::size_t i = 0; i < entries_.size(); ++i) {
        w[i].sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
        w[i].dstSet = set;
        w[i].dstBinding = entries_[i].binding;
        w[i].descriptorCount = 1;
        w[i].descriptorType = entries_[i].type;
        if (entries_[i].is_image) {
            w[i].pImageInfo = &entries_[i].image;
        } else {
            w[i].pBufferInfo = &entries_[i].buffer;
        }
    }
    vkUpdateDescriptorSets(device, static_cast<std::uint32_t>(w.size()), w.data(), 0, nullptr);
    entries_.clear();
}

}  // namespace viper::render
