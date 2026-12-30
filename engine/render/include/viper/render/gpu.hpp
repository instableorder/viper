// Vulkan resource helpers for the renderer: buffers, images, shader modules,
// graphics and compute pipelines, barriers.
//
// Memory: the Vulkan Memory Allocator (VMA) places buffers and images in
// large blocks, and reports the heap budget (VK_EXT_memory_budget where the
// driver has it). Pipelines are created through one pipeline cache, loaded
// from and saved to disk, so the driver compiles each pipeline once per
// driver version rather than at every start.
//
// Deferred destruction: an object the GPU may still use (a frame in flight)
// is handed to destroy_later() and destroyed kFramesInFlight frames later,
// so nothing waits for the GPU to go idle in the middle of a session.
//
// Failure is loud: a pipeline that cannot be built is logged with the
// Vulkan error, and the module that asked for it reports failure.
#pragma once

#include <viper/platform/window.hpp>

#include <cstdint>
#include <filesystem>
#include <functional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

struct VmaAllocator_T;
struct VmaAllocation_T;

namespace viper::render {

// Frames the CPU may record ahead of the GPU.
inline constexpr std::uint32_t kFramesInFlight = 2;

// SPIR-V words of a compiled shader (src/shaders, built by viper_add_shaders),
// empty if there is no such shader.
[[nodiscard]] std::span<const std::uint32_t> shader(std::string_view name);

// A buffer and the state the render graph tracks for it between passes.
struct Buffer {
    VkBuffer buffer = VK_NULL_HANDLE;
    VmaAllocation_T* allocation = nullptr;
    VkDeviceSize size = 0;
    void* mapped = nullptr;  // host-visible buffers stay mapped
    std::string name;        // for the pass list

    // Tracked state (render graph): the current users, and the last write
    // they were made to wait for.
    VkPipelineStageFlags2 stage = VK_PIPELINE_STAGE_2_NONE;
    VkAccessFlags2 access = VK_ACCESS_2_NONE;
    VkPipelineStageFlags2 write_stage = VK_PIPELINE_STAGE_2_NONE;
    VkAccessFlags2 write_access = VK_ACCESS_2_NONE;
};

// An image and the state the render graph tracks for it between passes.
struct Image {
    VkImage image = VK_NULL_HANDLE;
    VmaAllocation_T* allocation = nullptr;
    VkImageView view = VK_NULL_HANDLE;  // all layers and mips
    VkFormat format = VK_FORMAT_UNDEFINED;
    VkExtent3D extent{};
    std::uint32_t layers = 1;
    std::uint32_t mips = 1;
    VkImageAspectFlags aspect = VK_IMAGE_ASPECT_COLOR_BIT;
    VkDeviceSize bytes = 0;
    bool owned = true;  // false for swapchain images
    std::string name;   // for debuggers, the pass list and validation messages

    // Tracked state (render graph): layout, the current users, and the
    // last write they were made to wait for.
    VkImageLayout layout = VK_IMAGE_LAYOUT_UNDEFINED;
    VkPipelineStageFlags2 stage = VK_PIPELINE_STAGE_2_NONE;
    VkAccessFlags2 access = VK_ACCESS_2_NONE;
    VkPipelineStageFlags2 write_stage = VK_PIPELINE_STAGE_2_NONE;
    VkAccessFlags2 write_access = VK_ACCESS_2_NONE;
};

struct ImageDesc {
    VkFormat format = VK_FORMAT_R8G8B8A8_UNORM;
    VkExtent3D extent{1, 1, 1};
    std::uint32_t layers = 1;
    std::uint32_t mips = 1;
    VkSampleCountFlagBits samples = VK_SAMPLE_COUNT_1_BIT;
    VkImageUsageFlags usage = VK_IMAGE_USAGE_SAMPLED_BIT;
    VkImageType type = VK_IMAGE_TYPE_2D;
    VkImageViewType view_type = VK_IMAGE_VIEW_TYPE_2D;
    VkImageAspectFlags aspect = VK_IMAGE_ASPECT_COLOR_BIT;
};

struct MemoryBudget {
    std::uint64_t used = 0;    // bytes this process uses on the device-local heaps
    std::uint64_t budget = 0;  // bytes the driver says it may use there: less when others use more
    std::uint64_t ours = 0;    // bytes of the renderer's own allocations there

    // With less than this left the driver may move images to the PC's memory,
    // where drawing into them is tens of times slower.
    static constexpr std::int64_t kLowBytes = std::int64_t{512} << 20;
    [[nodiscard]] constexpr std::int64_t left() const noexcept {
        return static_cast<std::int64_t>(budget) - static_cast<std::int64_t>(used);
    }
};

class Gpu {
public:
    // `pipeline_cache_dir`: where the pipeline cache is loaded from and saved
    // to, one file per GPU (empty: in memory only).
    explicit Gpu(platform::VulkanDevice& device,
                 const std::filesystem::path& pipeline_cache_dir = {});
    Gpu(const Gpu&) = delete;
    Gpu& operator=(const Gpu&) = delete;
    Gpu(Gpu&&) = delete;
    Gpu& operator=(Gpu&&) = delete;
    ~Gpu();

    [[nodiscard]] VkDevice device() const noexcept { return dev_.device(); }
    [[nodiscard]] VkPhysicalDevice physical() const noexcept { return dev_.physical(); }
    [[nodiscard]] VkQueue queue() const noexcept { return dev_.queue(); }
    [[nodiscard]] std::uint32_t queue_family() const noexcept { return dev_.queue_family(); }
    [[nodiscard]] const VkPhysicalDeviceLimits& limits() const noexcept { return limits_; }
    [[nodiscard]] float timestamp_period_ns() const noexcept { return limits_.timestampPeriod; }
    [[nodiscard]] bool timestamps() const noexcept { return timestamps_; }
    // Anisotropic filtering was enabled on the device.
    [[nodiscard]] bool anisotropy() const noexcept { return dev_.anisotropy(); }
    [[nodiscard]] bool independent_blend() const noexcept { return dev_.independent_blend(); }
    [[nodiscard]] bool storage_image_extended() const noexcept {
        return dev_.storage_image_extended();
    }
    [[nodiscard]] bool texture_bc() const noexcept { return dev_.texture_bc(); }
    [[nodiscard]] bool barycentrics() const noexcept { return dev_.barycentrics(); }
    [[nodiscard]] bool pipeline_statistics() const noexcept { return dev_.pipeline_statistics(); }
    [[nodiscard]] bool fragment_counts() const noexcept { return dev_.fragment_counts(); }
    [[nodiscard]] bool bindless() const noexcept { return dev_.bindless(); }
    [[nodiscard]] bool multi_draw_indirect() const noexcept { return dev_.multi_draw_indirect(); }
    [[nodiscard]] bool draw_indirect_count() const noexcept { return dev_.draw_indirect_count(); }
    [[nodiscard]] std::uint32_t shading_rate_texel() const noexcept {
        return dev_.shading_rate_texel();
    }
    // Device-local bytes allocated through this object.
    [[nodiscard]] std::uint64_t allocated_bytes() const noexcept;
    // As of a second or so ago: begin_frame() asks the driver now and then.
    [[nodiscard]] MemoryBudget memory_budget() const noexcept;
    [[nodiscard]] VkPipelineCache pipeline_cache() const noexcept { return pipeline_cache_; }
    // How MSAA depth is resolved at the end of the scene pass: the nearest
    // sample (MAX in reverse-Z) where the GPU can, else sample 0.
    [[nodiscard]] VkResolveModeFlagBits depth_resolve_mode() const noexcept {
        return depth_resolve_;
    }
    [[nodiscard]] const platform::VulkanDevice& device_info() const noexcept { return dev_; }

    [[nodiscard]] Buffer create_buffer(VkDeviceSize size, VkBufferUsageFlags usage,
                                       bool host_visible, std::string_view name);
    void destroy(Buffer& b);

    [[nodiscard]] Image create_image(const ImageDesc& desc, std::string_view name);
    void destroy(Image& image);

    // Destroy once the frames now in flight are done with it (the handles
    // are reset here). Runs at the start of the frame kFramesInFlight later.
    void destroy_later(Buffer& b);
    void destroy_later(Image& image);
    void destroy_later(VkPipeline& pipeline);
    void destroy_later(VkImageView& view);
    void defer(std::function<void()> destroy);
    // A frame begins (its fence has been waited on): run what is due.
    void begin_frame();
    // Run everything deferred now (the GPU must be idle).
    void flush_deferred();

    // Write the pipeline cache to its file (also done on destruction).
    void save_pipeline_cache() const;

    // A view of one layer and one mip (for compute writes or attachments).
    [[nodiscard]] VkImageView create_view(const Image& image, VkImageViewType type,
                                          std::uint32_t base_layer, std::uint32_t layers,
                                          std::uint32_t base_mip = 0, std::uint32_t mips = 1);

    [[nodiscard]] VkShaderModule shader_module(std::string_view name);

    // Name an object for validation messages and GPU debuggers.
    void set_name(VkObjectType type, std::uint64_t handle, std::string_view name);

    // Run a one-off command buffer and wait for it (startup work only).
    template <typename F>
    void submit_now(F&& record) {
        VkCommandBuffer cmd = begin_once();
        record(cmd);
        end_once(cmd);
    }

private:
    VkCommandBuffer begin_once();
    void end_once(VkCommandBuffer cmd);
    void load_pipeline_cache();

    struct Deferred {
        std::uint64_t frame = 0;
        std::function<void()> destroy;
    };

    platform::VulkanDevice& dev_;
    VkPhysicalDeviceMemoryProperties memory_{};
    VkPhysicalDeviceLimits limits_{};
    VkPhysicalDeviceProperties props_{};
    VkResolveModeFlagBits depth_resolve_ = VK_RESOLVE_MODE_SAMPLE_ZERO_BIT;
    bool timestamps_ = false;
    VmaAllocator_T* allocator_ = nullptr;
    VkCommandPool once_pool_ = VK_NULL_HANDLE;
    std::filesystem::path cache_file_;
    VkPipelineCache pipeline_cache_ = VK_NULL_HANDLE;
    std::uint64_t frame_ = 0;
    std::vector<Deferred> deferred_;
};

// Image barrier from the image's tracked state to a new one; updates it.
void transition(VkCommandBuffer cmd, Image& image, VkImageLayout layout,
                VkPipelineStageFlags2 stage, VkAccessFlags2 access);

// Barrier for a range of layers/mips of an image with explicit states (the
// tracked state is not changed).
void image_barrier(VkCommandBuffer cmd, VkImage image, VkImageAspectFlags aspect,
                   VkImageLayout from, VkImageLayout to, VkPipelineStageFlags2 src_stage,
                   VkAccessFlags2 src_access, VkPipelineStageFlags2 dst_stage,
                   VkAccessFlags2 dst_access, std::uint32_t base_layer = 0,
                   std::uint32_t layers = VK_REMAINING_ARRAY_LAYERS, std::uint32_t base_mip = 0,
                   std::uint32_t mips = VK_REMAINING_MIP_LEVELS);

void memory_barrier(VkCommandBuffer cmd, VkPipelineStageFlags2 src_stage, VkAccessFlags2 src_access,
                    VkPipelineStageFlags2 dst_stage, VkAccessFlags2 dst_access);

// Graphics pipeline description for dynamic rendering. Vertex input is
// described by bindings/attributes; viewport and scissor are dynamic.
struct GraphicsPipelineDesc {
    std::string_view vertex;
    std::string_view fragment;  // empty: none (depth only)
    VkPipelineLayout layout = VK_NULL_HANDLE;
    std::vector<VkVertexInputBindingDescription> bindings;
    std::vector<VkVertexInputAttributeDescription> attributes;
    VkPrimitiveTopology topology = VK_PRIMITIVE_TOPOLOGY_TRIANGLE_LIST;
    VkCullModeFlags cull = VK_CULL_MODE_BACK_BIT;
    VkFrontFace front = VK_FRONT_FACE_COUNTER_CLOCKWISE;
    bool depth_test = true;
    bool depth_write = true;
    VkCompareOp depth_compare = VK_COMPARE_OP_GREATER;  // reverse-Z
    // Premultiplied: colour already multiplied by alpha (the UI's).
    enum class Blend : std::uint8_t { None, Alpha, Additive, Premultiplied } blend = Blend::None;
    std::vector<VkFormat> color_formats;
    // Per colour attachment (empty: all components everywhere). Blending
    // applies to attachment 0 only.
    std::vector<VkColorComponentFlags> write_masks;
    VkFormat depth_format = VK_FORMAT_UNDEFINED;
    std::uint32_t view_mask = 0;  // multiview: one bit per view
    VkSampleCountFlagBits samples = VK_SAMPLE_COUNT_1_BIT;
    // Blocks of 2 x 2 pixels are shaded at once, where the GPU can: for what is dear and soft. What
    // is covered and what is hidden is still worked out for each sample.
    bool coarse = false;
};

[[nodiscard]] VkPipeline create_graphics_pipeline(Gpu& gpu, const GraphicsPipelineDesc& d);
[[nodiscard]] VkPipeline create_compute_pipeline(Gpu& gpu, std::string_view shader,
                                                 VkPipelineLayout layout);

// Descriptor set layout from (binding, type, stages) triples, one descriptor each.
struct BindingDesc {
    std::uint32_t binding = 0;
    VkDescriptorType type = VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER;
    VkShaderStageFlags stages = VK_SHADER_STAGE_ALL;
};
[[nodiscard]] VkDescriptorSetLayout create_set_layout(Gpu& gpu,
                                                      std::span<const BindingDesc> bindings);
[[nodiscard]] VkPipelineLayout create_pipeline_layout(Gpu& gpu,
                                                      std::span<const VkDescriptorSetLayout> sets,
                                                      std::uint32_t push_bytes);

// Writes for one descriptor set.
class DescriptorWriter {
public:
    DescriptorWriter& buffer(std::uint32_t binding, VkDescriptorType type, const Buffer& b,
                             VkDeviceSize offset = 0, VkDeviceSize range = VK_WHOLE_SIZE);
    DescriptorWriter& image(std::uint32_t binding, VkDescriptorType type, VkImageView view,
                            VkImageLayout layout, VkSampler sampler = VK_NULL_HANDLE);
    void write(VkDevice device, VkDescriptorSet set);

private:
    struct Entry {
        std::uint32_t binding;
        VkDescriptorType type;
        VkDescriptorBufferInfo buffer;
        VkDescriptorImageInfo image;
        bool is_image;
    };
    std::vector<Entry> entries_;
};

}  // namespace viper::render
