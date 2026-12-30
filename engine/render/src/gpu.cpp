#include <viper/core/log.hpp>
#include <viper/platform/platform.hpp>
#include <viper/render/gpu.hpp>

#include <algorithm>
#include <array>
#include <cstring>
#include <format>
#include <fstream>
#include <iterator>
#include <string>
#include <system_error>
#include <vk_mem_alloc.h>
#include <volk.h>  // before VMA: the Vulkan declarations without prototypes

namespace viper::render {

Gpu::Gpu(platform::VulkanDevice& device, const std::filesystem::path& pipeline_cache_dir)
    : dev_(device) {
    vkGetPhysicalDeviceMemoryProperties(dev_.physical(), &memory_);
    vkGetPhysicalDeviceProperties(dev_.physical(), &props_);
    VkPhysicalDeviceDepthStencilResolveProperties dsr{};
    dsr.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_DEPTH_STENCIL_RESOLVE_PROPERTIES;
    VkPhysicalDeviceProperties2 p2{};
    p2.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_PROPERTIES_2;
    p2.pNext = &dsr;
    vkGetPhysicalDeviceProperties2(dev_.physical(), &p2);
    if ((dsr.supportedDepthResolveModes & VK_RESOLVE_MODE_MAX_BIT) != 0) {
        depth_resolve_ = VK_RESOLVE_MODE_MAX_BIT;
    }
    if (!pipeline_cache_dir.empty()) {
        cache_file_ =
            pipeline_cache_dir / std::format("{:04x}-{:04x}.bin", props_.vendorID, props_.deviceID);
    }
    limits_ = props_.limits;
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
    if (vkCreateCommandPool(dev_.device(), &pci, nullptr, &once_pool_) != VK_SUCCESS) {
        VIPER_LOG_ERROR("render", "cannot create the one-off command pool");
    }

    VmaVulkanFunctions fns{};
    fns.vkGetInstanceProcAddr = vkGetInstanceProcAddr;
    fns.vkGetDeviceProcAddr = vkGetDeviceProcAddr;
    VmaAllocatorCreateInfo ai{};
    ai.physicalDevice = dev_.physical();
    ai.device = dev_.device();
    ai.instance = dev_.instance();
    ai.vulkanApiVersion = VK_API_VERSION_1_3;
    ai.pVulkanFunctions = &fns;
    if (dev_.memory_budget()) {
        ai.flags |= VMA_ALLOCATOR_CREATE_EXT_MEMORY_BUDGET_BIT;
    }
    if (const VkResult r = vmaCreateAllocator(&ai, &allocator_); r != VK_SUCCESS) {
        VIPER_LOG_ERROR("render", "cannot create the memory allocator: {}",
                        platform::vk_result_name(r));
        allocator_ = nullptr;
    }
    load_pipeline_cache();
}

Gpu::~Gpu() {
    flush_deferred();
    save_pipeline_cache();
    if (pipeline_cache_ != VK_NULL_HANDLE) {
        vkDestroyPipelineCache(dev_.device(), pipeline_cache_, nullptr);
    }
    if (once_pool_ != VK_NULL_HANDLE) {
        vkDestroyCommandPool(dev_.device(), once_pool_, nullptr);
    }
    if (allocator_ != nullptr) {
        vmaDestroyAllocator(allocator_);
    }
}

namespace {

// The header Vulkan writes at the start of pipeline cache data (version one).
struct CacheHeader {
    std::uint32_t length;
    std::uint32_t version;
    std::uint32_t vendor;
    std::uint32_t device;
    std::array<std::uint8_t, VK_UUID_SIZE> uuid;
};

}  // namespace

void Gpu::load_pipeline_cache() {
    std::vector<char> data;
    if (!cache_file_.empty()) {
        std::ifstream in(cache_file_, std::ios::binary);
        data.assign(std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>());
        // Only data this driver wrote: another GPU's or driver version's is
        // dropped here rather than trusted to the driver's own check.
        CacheHeader h{};
        if (data.size() >= sizeof(h)) {
            std::memcpy(&h, data.data(), sizeof(h));
        }
        if (data.size() < sizeof(h) || h.version != VK_PIPELINE_CACHE_HEADER_VERSION_ONE ||
            h.vendor != props_.vendorID || h.device != props_.deviceID ||
            std::memcmp(h.uuid.data(), props_.pipelineCacheUUID, VK_UUID_SIZE) != 0) {
            if (!data.empty()) {
                VIPER_LOG_INFO("render", "pipeline cache {} is for another driver: starting anew",
                               cache_file_.string());
            }
            data.clear();
        }
    }
    VkPipelineCacheCreateInfo ci{};
    ci.sType = VK_STRUCTURE_TYPE_PIPELINE_CACHE_CREATE_INFO;
    ci.initialDataSize = data.size();
    ci.pInitialData = data.empty() ? nullptr : data.data();
    if (const VkResult r = vkCreatePipelineCache(device(), &ci, nullptr, &pipeline_cache_);
        r != VK_SUCCESS) {
        VIPER_LOG_WARN("render", "no pipeline cache: {}", platform::vk_result_name(r));
        pipeline_cache_ = VK_NULL_HANDLE;
        return;
    }
    VIPER_LOG_INFO("render", "pipeline cache: {} ({} KB loaded)",
                   cache_file_.empty() ? std::string{"in memory"} : cache_file_.string(),
                   data.size() / 1024);
}

void Gpu::save_pipeline_cache() const {
    if (pipeline_cache_ == VK_NULL_HANDLE || cache_file_.empty()) {
        return;
    }
    std::size_t size = 0;
    if (vkGetPipelineCacheData(device(), pipeline_cache_, &size, nullptr) != VK_SUCCESS ||
        size == 0) {
        return;
    }
    std::vector<char> data(size);
    if (vkGetPipelineCacheData(device(), pipeline_cache_, &size, data.data()) != VK_SUCCESS) {
        return;
    }
    std::error_code ec;
    std::filesystem::create_directories(cache_file_.parent_path(), ec);
    // Written next to the file and renamed: a crash never leaves half a cache.
    const std::filesystem::path tmp = cache_file_.string() + ".tmp";
    {
        std::ofstream out(tmp, std::ios::binary | std::ios::trunc);
        out.write(data.data(), static_cast<std::streamsize>(size));
        if (!out) {
            VIPER_LOG_WARN("render", "cannot write the pipeline cache {}", tmp.string());
            return;
        }
    }
    std::filesystem::rename(tmp, cache_file_, ec);
    if (ec) {
        VIPER_LOG_WARN("render", "cannot write the pipeline cache {}: {}", cache_file_.string(),
                       ec.message());
    }
}

std::uint64_t Gpu::allocated_bytes() const noexcept {
    return memory_budget().ours;
}

MemoryBudget Gpu::memory_budget() const noexcept {
    MemoryBudget m;
    if (allocator_ == nullptr) {
        return m;
    }
    std::array<VmaBudget, VK_MAX_MEMORY_HEAPS> b{};
    vmaGetHeapBudgets(allocator_, b.data());
    for (std::uint32_t i = 0; i < memory_.memoryHeapCount; ++i) {
        if ((memory_.memoryHeaps[i].flags & VK_MEMORY_HEAP_DEVICE_LOCAL_BIT) != 0) {
            m.used += b[i].usage;
            m.budget += b[i].budget;
            m.ours += b[i].statistics.allocationBytes;
        }
    }
    return m;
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
    if (allocator_ == nullptr) {
        return b;
    }
    VkBufferCreateInfo ci{};
    ci.sType = VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO;
    ci.size = size;
    ci.usage = usage;
    ci.sharingMode = VK_SHARING_MODE_EXCLUSIVE;
    VmaAllocationCreateInfo ai{};
    ai.usage = VMA_MEMORY_USAGE_AUTO;
    if (host_visible) {
        // Written by the CPU in order (uniforms, staging, HUD lines), read
        // back only for small results (exposure): kept mapped.
        ai.flags = VMA_ALLOCATION_CREATE_HOST_ACCESS_RANDOM_BIT | VMA_ALLOCATION_CREATE_MAPPED_BIT;
        ai.requiredFlags =
            VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT;
    } else {
        ai.usage = VMA_MEMORY_USAGE_AUTO_PREFER_DEVICE;
    }
    VmaAllocationInfo info{};
    if (const VkResult r = vmaCreateBuffer(allocator_, &ci, &ai, &b.buffer, &b.allocation, &info);
        r != VK_SUCCESS) {
        VIPER_LOG_ERROR("render", "cannot create buffer {} ({} bytes): {}", name, size,
                        platform::vk_result_name(r));
        return {};
    }
    b.mapped = host_visible ? info.pMappedData : nullptr;
    b.size = size;
    b.name = std::string{name};
    set_name(VK_OBJECT_TYPE_BUFFER, reinterpret_cast<std::uint64_t>(b.buffer), name);
    vmaSetAllocationName(allocator_, b.allocation, std::string{name}.c_str());
    return b;
}

void Gpu::destroy(Buffer& b) {
    if (b.buffer != VK_NULL_HANDLE && allocator_ != nullptr) {
        vmaDestroyBuffer(allocator_, b.buffer, b.allocation);
    }
    b = {};
}

Image Gpu::create_image(const ImageDesc& d, std::string_view name) {
    Image img;
    if (allocator_ == nullptr) {
        return img;
    }
    VkImageCreateInfo ci{};
    ci.sType = VK_STRUCTURE_TYPE_IMAGE_CREATE_INFO;
    ci.imageType = d.type;
    ci.format = d.format;
    ci.extent = d.extent;
    ci.mipLevels = d.mips;
    ci.arrayLayers = d.layers;
    ci.samples = d.samples;
    ci.tiling = VK_IMAGE_TILING_OPTIMAL;
    ci.usage = d.usage;
    ci.sharingMode = VK_SHARING_MODE_EXCLUSIVE;
    ci.initialLayout = VK_IMAGE_LAYOUT_UNDEFINED;
    VmaAllocationCreateInfo ai{};
    ai.usage = VMA_MEMORY_USAGE_AUTO_PREFER_DEVICE;
    // Render targets get their own memory block (drivers place them better).
    if ((d.usage & (VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT |
                    VK_IMAGE_USAGE_DEPTH_STENCIL_ATTACHMENT_BIT)) != 0) {
        ai.flags = VMA_ALLOCATION_CREATE_DEDICATED_MEMORY_BIT;
    }
    VmaAllocationInfo info{};
    if (const VkResult r = vmaCreateImage(allocator_, &ci, &ai, &img.image, &img.allocation, &info);
        r != VK_SUCCESS) {
        VIPER_LOG_ERROR("render", "cannot create image {}: {}", name, platform::vk_result_name(r));
        return {};
    }
    img.bytes = info.size;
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
    if (const VkResult r = vkCreateImageView(device(), &vi, nullptr, &img.view); r != VK_SUCCESS) {
        VIPER_LOG_ERROR("render", "cannot create the view of image {}: {}", name,
                        platform::vk_result_name(r));
        vmaDestroyImage(allocator_, img.image, img.allocation);
        return {};
    }
    img.name = name;
    set_name(VK_OBJECT_TYPE_IMAGE, reinterpret_cast<std::uint64_t>(img.image), name);
    vmaSetAllocationName(allocator_, img.allocation, std::string{name}.c_str());
    return img;
}

void Gpu::destroy(Image& img) {
    if (img.owned) {
        if (img.view != VK_NULL_HANDLE) {
            vkDestroyImageView(device(), img.view, nullptr);
        }
        if (img.image != VK_NULL_HANDLE && allocator_ != nullptr) {
            vmaDestroyImage(allocator_, img.image, img.allocation);
        }
    }
    img = {};
}

void Gpu::defer(std::function<void()> destroy) {
    deferred_.push_back({frame_, std::move(destroy)});
}

void Gpu::destroy_later(Buffer& b) {
    if (b.buffer != VK_NULL_HANDLE) {
        defer([this, b]() mutable { destroy(b); });
    }
    b = {};
}

void Gpu::destroy_later(Image& image) {
    if (image.image != VK_NULL_HANDLE && image.owned) {
        defer([this, image]() mutable { destroy(image); });
    }
    image = {};
}

void Gpu::destroy_later(VkPipeline& pipeline) {
    if (pipeline != VK_NULL_HANDLE) {
        defer([d = device(), p = pipeline] { vkDestroyPipeline(d, p, nullptr); });
    }
    pipeline = VK_NULL_HANDLE;
}

void Gpu::destroy_later(VkImageView& view) {
    if (view != VK_NULL_HANDLE) {
        defer([d = device(), v = view] { vkDestroyImageView(d, v, nullptr); });
    }
    view = VK_NULL_HANDLE;
}

void Gpu::begin_frame() {
    ++frame_;
    constexpr std::uint64_t kBudgetFrames = 64;
    if (frame_ % kBudgetFrames == 0) {
        vmaSetCurrentFrameIndex(allocator_, static_cast<std::uint32_t>(frame_));
    }
    // Queued during frame f: the GPU is done with it once frame
    // f + kFramesInFlight starts (its fence covered frame f).
    std::size_t done = 0;
    while (done < deferred_.size() && deferred_[done].frame + kFramesInFlight <= frame_) {
        deferred_[done].destroy();
        ++done;
    }
    deferred_.erase(deferred_.begin(), deferred_.begin() + static_cast<std::ptrdiff_t>(done));
}

void Gpu::flush_deferred() {
    for (Deferred& d : deferred_) {
        d.destroy();
    }
    deferred_.clear();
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
    const bool shaded = !d.fragment.empty();
    const VkShaderModule fs = shaded ? gpu.shader_module(d.fragment) : VK_NULL_HANDLE;
    if (vs == VK_NULL_HANDLE || (shaded && fs == VK_NULL_HANDLE)) {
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
    ms.rasterizationSamples = d.samples;

    VkPipelineDepthStencilStateCreateInfo ds{};
    ds.sType = VK_STRUCTURE_TYPE_PIPELINE_DEPTH_STENCIL_STATE_CREATE_INFO;
    ds.depthTestEnable = d.depth_test ? VK_TRUE : VK_FALSE;
    ds.depthWriteEnable = d.depth_write ? VK_TRUE : VK_FALSE;
    ds.depthCompareOp = d.depth_compare;

    std::vector<VkPipelineColorBlendAttachmentState> blends(d.color_formats.size());
    for (std::size_t i = 0; i < blends.size(); ++i) {
        VkPipelineColorBlendAttachmentState& b = blends[i];
        b.colorWriteMask = i < d.write_masks.size()
                               ? d.write_masks[i]
                               : VK_COLOR_COMPONENT_R_BIT | VK_COLOR_COMPONENT_G_BIT |
                                     VK_COLOR_COMPONENT_B_BIT | VK_COLOR_COMPONENT_A_BIT;
        if (i > 0) {
            continue;  // velocity and other data targets are never blended
        }
        if (d.blend == GraphicsPipelineDesc::Blend::Alpha) {
            b.blendEnable = VK_TRUE;
            b.srcColorBlendFactor = VK_BLEND_FACTOR_SRC_ALPHA;
            b.dstColorBlendFactor = VK_BLEND_FACTOR_ONE_MINUS_SRC_ALPHA;
            b.colorBlendOp = VK_BLEND_OP_ADD;
            b.srcAlphaBlendFactor = VK_BLEND_FACTOR_ONE;
            b.dstAlphaBlendFactor = VK_BLEND_FACTOR_ONE_MINUS_SRC_ALPHA;
            b.alphaBlendOp = VK_BLEND_OP_ADD;
        } else if (d.blend == GraphicsPipelineDesc::Blend::Premultiplied) {
            b.blendEnable = VK_TRUE;
            b.srcColorBlendFactor = VK_BLEND_FACTOR_ONE;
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

    // For both eyes at once: may be drawn with an image of rates (EdgeRate), which replaces 1 x 1.
    // It asks for no more than 2 x 2.
    VkPipelineFragmentShadingRateStateCreateInfoKHR rate{};
    rate.sType = VK_STRUCTURE_TYPE_PIPELINE_FRAGMENT_SHADING_RATE_STATE_CREATE_INFO_KHR;
    rate.fragmentSize = d.coarse ? VkExtent2D{2, 2} : VkExtent2D{1, 1};
    rate.combinerOps[0] = VK_FRAGMENT_SHADING_RATE_COMBINER_OP_KEEP_KHR;
    rate.combinerOps[1] = d.coarse ? VK_FRAGMENT_SHADING_RATE_COMBINER_OP_KEEP_KHR
                                   : VK_FRAGMENT_SHADING_RATE_COMBINER_OP_REPLACE_KHR;
    const bool rated = gpu.shading_rate_texel() > 0 && d.view_mask != 0;

    VkGraphicsPipelineCreateInfo ci{};
    ci.sType = VK_STRUCTURE_TYPE_GRAPHICS_PIPELINE_CREATE_INFO;
    if (rated) {
        rate.pNext = &rci;
        ci.flags = VK_PIPELINE_CREATE_RENDERING_FRAGMENT_SHADING_RATE_ATTACHMENT_BIT_KHR;
    }
    ci.pNext = rated ? static_cast<const void*>(&rate) : static_cast<const void*>(&rci);
    ci.stageCount = shaded ? 2 : 1;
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
    if (const VkResult r =
            vkCreateGraphicsPipelines(gpu.device(), gpu.pipeline_cache(), 1, &ci, nullptr, &p);
        r != VK_SUCCESS) {
        VIPER_LOG_ERROR("render", "cannot create pipeline {} / {}: {}", d.vertex, d.fragment,
                        platform::vk_result_name(r));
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
    if (const VkResult r =
            vkCreateComputePipelines(gpu.device(), gpu.pipeline_cache(), 1, &ci, nullptr, &p);
        r != VK_SUCCESS) {
        VIPER_LOG_ERROR("render", "cannot create compute pipeline {}: {}", shader_name,
                        platform::vk_result_name(r));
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
