// Window, Vulkan 1.3 device and swapchain (Phase 1 M2 platform layer).
//
// SDL3 provides the window and input events on Linux (Wayland or X11) and
// Windows; Vulkan is loaded at run time through volk, so no Vulkan SDK or
// import library is needed to build. Requires Vulkan 1.3 with dynamic
// rendering and synchronization2.
//
// Validation layers are enabled on request (--validation); their messages go
// to the log under "vk" and are counted, so a run can assert it saw none.
#pragma once

#include <cstdint>
#include <string>
#include <vector>
#include <volk.h>

struct SDL_Window;
union SDL_Event;

namespace viper::platform {

struct WindowOptions {
    std::string title = "Viper";
    int width = 1600;
    int height = 900;
    bool fullscreen = false;
    std::string video_driver;  // "wayland", "x11", "windows"; empty: SDL's choice
};

class Window {
public:
    explicit Window(const WindowOptions& options);
    Window(const Window&) = delete;
    Window& operator=(const Window&) = delete;
    Window(Window&&) = delete;
    Window& operator=(Window&&) = delete;
    ~Window();

    [[nodiscard]] bool ok() const noexcept { return window_ != nullptr; }
    [[nodiscard]] SDL_Window* sdl() const noexcept { return window_; }

    // Size of the drawable area in pixels (0 x 0 while minimised).
    void pixel_size(std::uint32_t& width, std::uint32_t& height) const;

    void toggle_fullscreen();
    [[nodiscard]] bool fullscreen() const noexcept { return fullscreen_; }
    [[nodiscard]] std::string video_driver() const;

private:
    SDL_Window* window_ = nullptr;
    bool fullscreen_ = false;
};

// Lets another API create the Vulkan instance and device, and choose the
// GPU: OpenXR's XR_KHR_vulkan_enable2 (engine/xr) adds the extensions its
// runtime needs and must use the GPU the headset is connected to. Called
// with Vulkan's create infos as the window would pass them.
class VulkanHooks {
public:
    VulkanHooks() = default;
    VulkanHooks(const VulkanHooks&) = delete;
    VulkanHooks& operator=(const VulkanHooks&) = delete;
    VulkanHooks(VulkanHooks&&) = delete;
    VulkanHooks& operator=(VulkanHooks&&) = delete;
    virtual ~VulkanHooks() = default;

    virtual VkResult create_instance(const VkInstanceCreateInfo& info, VkInstance& out) = 0;
    // The GPU to use, or VK_NULL_HANDLE to let the window choose.
    virtual VkPhysicalDevice physical_device(VkInstance instance) = 0;
    virtual VkResult create_device(VkPhysicalDevice physical, const VkDeviceCreateInfo& info,
                                   VkDevice& out) = 0;
};

struct VulkanOptions {
    bool validation = false;
    bool vsync = true;
    VulkanHooks* hooks = nullptr;  // not owned; outlives the device's creation
};

// Instance, surface, physical and logical device, one graphics+present queue.
class VulkanDevice {
public:
    VulkanDevice(Window& window, const VulkanOptions& options);
    VulkanDevice(const VulkanDevice&) = delete;
    VulkanDevice& operator=(const VulkanDevice&) = delete;
    VulkanDevice(VulkanDevice&&) = delete;
    VulkanDevice& operator=(VulkanDevice&&) = delete;
    ~VulkanDevice();

    [[nodiscard]] bool ok() const noexcept { return device_ != VK_NULL_HANDLE; }
    [[nodiscard]] VkInstance instance() const noexcept { return instance_; }
    [[nodiscard]] VkSurfaceKHR surface() const noexcept { return surface_; }
    [[nodiscard]] VkPhysicalDevice physical() const noexcept { return physical_; }
    [[nodiscard]] VkDevice device() const noexcept { return device_; }
    [[nodiscard]] VkQueue queue() const noexcept { return queue_; }
    [[nodiscard]] std::uint32_t queue_family() const noexcept { return queue_family_; }
    [[nodiscard]] const std::string& device_name() const noexcept { return device_name_; }
    [[nodiscard]] std::uint32_t vendor_id() const noexcept { return vendor_id_; }
    // As the driver reports it; the encoding is the vendor's (see the bench).
    [[nodiscard]] std::uint32_t driver_version() const noexcept { return driver_version_; }
    [[nodiscard]] bool vsync() const noexcept { return vsync_; }
    [[nodiscard]] bool anisotropy() const noexcept { return anisotropy_; }
    // Per-attachment blend state and write masks (the velocity target).
    [[nodiscard]] bool independent_blend() const noexcept { return independent_blend_; }
    // Storage images in the extended formats (r8, r16, ...) were enabled.
    [[nodiscard]] bool storage_image_extended() const noexcept { return storage_extended_; }
    // The GPU can count triangles and shaded pixels.
    [[nodiscard]] bool pipeline_statistics() const noexcept { return pipeline_statistics_; }
    // Fragment shaders can tell where they are in their triangle.
    [[nodiscard]] bool barycentrics() const noexcept { return barycentrics_; }
    // Fragment shaders may write buffers and know the group they run in.
    [[nodiscard]] bool fragment_counts() const noexcept { return fragment_counts_; }
    // BC1-7 compressed textures (terrain imagery in BC7).
    [[nodiscard]] bool texture_bc() const noexcept { return texture_bc_; }
    // VK_EXT_memory_budget is enabled: the allocator reads real heap budgets.
    [[nodiscard]] bool memory_budget() const noexcept { return memory_budget_; }
    // Descriptor indexing for one bindless texture table (sampled image
    // arrays: runtime size, partially bound, update after bind, non-uniform).
    [[nodiscard]] bool bindless() const noexcept { return bindless_; }
    // Indirect draws (the stress scene's GPU-culled draws): enabled where the GPU has them,
    // never required at start. multiDrawIndirect is a device feature; drawIndirectCount is
    // VK_KHR_draw_indirect_count (core in 1.2, enabled by the extension: the device chain
    // cannot carry Vulkan12Features beside an OpenXR runtime's own 1.2 structures).
    [[nodiscard]] bool multi_draw_indirect() const noexcept { return multi_draw_indirect_; }
    [[nodiscard]] bool draw_indirect_count() const noexcept { return draw_indirect_count_; }

    // VK_KHR_fragment_shading_rate with an image that says for each eye where to shade blocks of
    // pixels at once: the pixels along a side of its texels, 0 if the GPU does not have all of
    // that.
    [[nodiscard]] std::uint32_t shading_rate_texel() const noexcept { return shading_rate_texel_; }

    // Validation messages of warning or error severity seen so far.
    [[nodiscard]] static std::uint64_t validation_warnings() noexcept;
    [[nodiscard]] static std::uint64_t validation_errors() noexcept;

private:
    bool create_instance(Window& window, bool validation);
    bool pick_physical_device();
    bool create_device();

    VulkanHooks* hooks_ = nullptr;  // only during construction

    VkInstance instance_ = VK_NULL_HANDLE;
    VkDebugUtilsMessengerEXT messenger_ = VK_NULL_HANDLE;
    VkSurfaceKHR surface_ = VK_NULL_HANDLE;
    VkPhysicalDevice physical_ = VK_NULL_HANDLE;
    VkDevice device_ = VK_NULL_HANDLE;
    VkQueue queue_ = VK_NULL_HANDLE;
    std::uint32_t queue_family_ = 0;
    std::string device_name_;
    std::uint32_t vendor_id_ = 0;
    std::uint32_t driver_version_ = 0;
    bool vsync_ = true;
    bool anisotropy_ = false;
    bool independent_blend_ = false;
    bool storage_extended_ = false;
    bool fragment_counts_ = false;
    bool pipeline_statistics_ = false;
    bool barycentrics_ = false;
    bool texture_bc_ = false;
    bool memory_budget_ = false;
    bool bindless_ = false;
    bool multi_draw_indirect_ = false;
    bool draw_indirect_count_ = false;
    std::uint32_t shading_rate_texel_ = 0;
};

class Swapchain {
public:
    explicit Swapchain(VulkanDevice& device) : dev_(device) {}
    Swapchain(const Swapchain&) = delete;
    Swapchain& operator=(const Swapchain&) = delete;
    Swapchain(Swapchain&&) = delete;
    Swapchain& operator=(Swapchain&&) = delete;
    ~Swapchain() { destroy(); }

    // (Re)create for the given drawable size. Waits for the device to idle.
    bool create(std::uint32_t width, std::uint32_t height);
    void destroy();

    [[nodiscard]] VkSwapchainKHR handle() const noexcept { return swapchain_; }
    [[nodiscard]] VkFormat format() const noexcept { return format_; }
    [[nodiscard]] VkExtent2D extent() const noexcept { return extent_; }
    [[nodiscard]] std::uint32_t image_count() const noexcept {
        return static_cast<std::uint32_t>(images_.size());
    }
    [[nodiscard]] std::uint32_t min_image_count() const noexcept { return min_image_count_; }
    [[nodiscard]] VkImage image(std::uint32_t i) const { return images_[i]; }
    [[nodiscard]] VkImageView view(std::uint32_t i) const { return views_[i]; }
    // Signalled when rendering to image i finishes; waited on by present.
    [[nodiscard]] VkSemaphore render_done(std::uint32_t i) const { return render_done_[i]; }
    [[nodiscard]] VkPresentModeKHR present_mode() const noexcept { return present_mode_; }
    // The images can be copied from (screenshots).
    [[nodiscard]] bool transfer_src() const noexcept { return transfer_src_; }

private:
    VulkanDevice& dev_;
    VkSwapchainKHR swapchain_ = VK_NULL_HANDLE;
    VkFormat format_ = VK_FORMAT_UNDEFINED;
    VkExtent2D extent_{};
    VkPresentModeKHR present_mode_ = VK_PRESENT_MODE_FIFO_KHR;
    bool transfer_src_ = false;
    std::uint32_t min_image_count_ = 2;
    std::vector<VkImage> images_;
    std::vector<VkImageView> views_;
    std::vector<VkSemaphore> render_done_;
};

// Human-readable VkResult for logs.
[[nodiscard]] const char* vk_result_name(VkResult r) noexcept;

}  // namespace viper::platform
