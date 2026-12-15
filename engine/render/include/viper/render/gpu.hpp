// Vulkan resource helpers for the renderer: buffers, images, shader modules,
// graphics and compute pipelines, barriers.
//
// Memory: one dedicated allocation per resource. The renderer owns a few
// dozen long-lived resources (pools for terrain vertices and textures, the
// atmosphere tables, per-frame buffers), so a general-purpose allocator is not
// needed yet; it becomes one when objects and clouds arrive.
#pragma once

#include <viper/platform/window.hpp>

#include <cstdint>
#include <span>
#include <string_view>
#include <vector>

namespace viper::render {

// SPIR-V words of a compiled shader (src/shaders, built by viper_add_shaders),
// empty if there is no such shader.
[[nodiscard]] std::span<const std::uint32_t> shader(std::string_view name);

struct Buffer {
    VkBuffer buffer = VK_NULL_HANDLE;
    VkDeviceMemory memory = VK_NULL_HANDLE;
    VkDeviceSize size = 0;
    void* mapped = nullptr;  // host-visible buffers stay mapped
};

// An image and the state the render graph tracks for it between passes.
struct Image {
    VkImage image = VK_NULL_HANDLE;
    VkDeviceMemory memory = VK_NULL_HANDLE;
    VkImageView view = VK_NULL_HANDLE;  // all layers and mips
    VkFormat format = VK_FORMAT_UNDEFINED;
    VkExtent3D extent{};
    std::uint32_t layers = 1;
    std::uint32_t mips = 1;
    VkImageAspectFlags aspect = VK_IMAGE_ASPECT_COLOR_BIT;
    VkDeviceSize bytes = 0;
    bool owned = true;  // false for swapchain images

    // Tracked state (render graph).
    VkImageLayout layout = VK_IMAGE_LAYOUT_UNDEFINED;
    VkPipelineStageFlags2 stage = VK_PIPELINE_STAGE_2_NONE;
    VkAccessFlags2 access = VK_ACCESS_2_NONE;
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

class Gpu {
public:
    explicit Gpu(platform::VulkanDevice& device);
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
    // Device-local bytes allocated through this object.
    [[nodiscard]] std::uint64_t allocated_bytes() const noexcept { return allocated_; }

    [[nodiscard]] Buffer create_buffer(VkDeviceSize size, VkBufferUsageFlags usage,
                                       bool host_visible, std::string_view name);
    void destroy(Buffer& b);

    [[nodiscard]] Image create_image(const ImageDesc& desc, std::string_view name);
    void destroy(Image& image);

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
    [[nodiscard]] std::uint32_t memory_type(std::uint32_t bits, VkMemoryPropertyFlags want) const;
    VkCommandBuffer begin_once();
    void end_once(VkCommandBuffer cmd);

    platform::VulkanDevice& dev_;
    VkPhysicalDeviceMemoryProperties memory_{};
    VkPhysicalDeviceLimits limits_{};
    bool timestamps_ = false;
    std::uint64_t allocated_ = 0;
    VkCommandPool once_pool_ = VK_NULL_HANDLE;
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
    std::string_view fragment;
    VkPipelineLayout layout = VK_NULL_HANDLE;
    std::vector<VkVertexInputBindingDescription> bindings;
    std::vector<VkVertexInputAttributeDescription> attributes;
    VkPrimitiveTopology topology = VK_PRIMITIVE_TOPOLOGY_TRIANGLE_LIST;
    VkCullModeFlags cull = VK_CULL_MODE_BACK_BIT;
    VkFrontFace front = VK_FRONT_FACE_COUNTER_CLOCKWISE;
    bool depth_test = true;
    bool depth_write = true;
    VkCompareOp depth_compare = VK_COMPARE_OP_GREATER;  // reverse-Z
    enum class Blend : std::uint8_t { None, Alpha, Additive } blend = Blend::None;
    std::vector<VkFormat> color_formats;
    VkFormat depth_format = VK_FORMAT_UNDEFINED;
    std::uint32_t view_mask = 0;  // multiview: one bit per view
    VkSampleCountFlagBits samples = VK_SAMPLE_COUNT_1_BIT;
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
