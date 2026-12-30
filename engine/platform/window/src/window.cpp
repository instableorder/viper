#include <viper/core/log.hpp>
#include <viper/platform/window.hpp>

// volk.h (via window.hpp) defines the Vulkan types first, so SDL_vulkan.h
// uses them instead of its own minimal declarations.
#include <SDL3/SDL.h>
#include <SDL3/SDL_vulkan.h>
#include <algorithm>
#include <array>
#include <atomic>
#include <cstring>
#include <format>
#include <string_view>
#include <vector>

namespace viper::platform {

namespace {

std::atomic<std::uint64_t> g_validation_warnings{0};
std::atomic<std::uint64_t> g_validation_errors{0};

VKAPI_ATTR VkBool32 VKAPI_CALL debug_callback(VkDebugUtilsMessageSeverityFlagBitsEXT severity,
                                              VkDebugUtilsMessageTypeFlagsEXT /*types*/,
                                              const VkDebugUtilsMessengerCallbackDataEXT* data,
                                              void* /*user*/) {
    const char* msg = data != nullptr && data->pMessage != nullptr ? data->pMessage : "";
    if ((severity & VK_DEBUG_UTILS_MESSAGE_SEVERITY_ERROR_BIT_EXT) != 0) {
        g_validation_errors.fetch_add(1);
        VIPER_LOG_ERROR("vk", "{}", msg);
    } else if ((severity & VK_DEBUG_UTILS_MESSAGE_SEVERITY_WARNING_BIT_EXT) != 0) {
        g_validation_warnings.fetch_add(1);
        VIPER_LOG_WARN("vk", "{}", msg);
    } else {
        VIPER_LOG_DEBUG("vk", "{}", msg);
    }
    return VK_FALSE;
}

bool has_layer(const char* name) {
    std::uint32_t n = 0;
    vkEnumerateInstanceLayerProperties(&n, nullptr);
    std::vector<VkLayerProperties> layers(n);
    vkEnumerateInstanceLayerProperties(&n, layers.data());
    return std::any_of(layers.begin(), layers.end(), [name](const VkLayerProperties& l) {
        return std::strcmp(l.layerName, name) == 0;
    });
}

bool has_instance_extension(const char* name) {
    std::uint32_t n = 0;
    vkEnumerateInstanceExtensionProperties(nullptr, &n, nullptr);
    std::vector<VkExtensionProperties> exts(n);
    vkEnumerateInstanceExtensionProperties(nullptr, &n, exts.data());
    return std::any_of(exts.begin(), exts.end(), [name](const VkExtensionProperties& e) {
        return std::strcmp(e.extensionName, name) == 0;
    });
}

bool has_device_extension(VkPhysicalDevice pd, const char* name) {
    std::uint32_t n = 0;
    vkEnumerateDeviceExtensionProperties(pd, nullptr, &n, nullptr);
    std::vector<VkExtensionProperties> exts(n);
    vkEnumerateDeviceExtensionProperties(pd, nullptr, &n, exts.data());
    return std::any_of(exts.begin(), exts.end(), [name](const VkExtensionProperties& e) {
        return std::strcmp(e.extensionName, name) == 0;
    });
}

std::string version_text(std::uint32_t v) {
    return std::format("{}.{}.{}", VK_API_VERSION_MAJOR(v), VK_API_VERSION_MINOR(v),
                       VK_API_VERSION_PATCH(v));
}

}  // namespace

const char* vk_result_name(VkResult r) noexcept {
    switch (r) {
        case VK_SUCCESS: return "VK_SUCCESS";
        case VK_NOT_READY: return "VK_NOT_READY";
        case VK_TIMEOUT: return "VK_TIMEOUT";
        case VK_SUBOPTIMAL_KHR: return "VK_SUBOPTIMAL_KHR";
        case VK_ERROR_OUT_OF_HOST_MEMORY: return "VK_ERROR_OUT_OF_HOST_MEMORY";
        case VK_ERROR_OUT_OF_DEVICE_MEMORY: return "VK_ERROR_OUT_OF_DEVICE_MEMORY";
        case VK_ERROR_INITIALIZATION_FAILED: return "VK_ERROR_INITIALIZATION_FAILED";
        case VK_ERROR_DEVICE_LOST: return "VK_ERROR_DEVICE_LOST";
        case VK_ERROR_LAYER_NOT_PRESENT: return "VK_ERROR_LAYER_NOT_PRESENT";
        case VK_ERROR_EXTENSION_NOT_PRESENT: return "VK_ERROR_EXTENSION_NOT_PRESENT";
        case VK_ERROR_FEATURE_NOT_PRESENT: return "VK_ERROR_FEATURE_NOT_PRESENT";
        case VK_ERROR_INCOMPATIBLE_DRIVER: return "VK_ERROR_INCOMPATIBLE_DRIVER";
        case VK_ERROR_SURFACE_LOST_KHR: return "VK_ERROR_SURFACE_LOST_KHR";
        case VK_ERROR_OUT_OF_DATE_KHR: return "VK_ERROR_OUT_OF_DATE_KHR";
        default: return "VkResult(other)";
    }
}

// --- Window --------------------------------------------------------------------

Window::Window(const WindowOptions& options) : fullscreen_(options.fullscreen) {
    if (!options.video_driver.empty()) {
        SDL_SetHint(SDL_HINT_VIDEO_DRIVER, options.video_driver.c_str());
    }
    if (!SDL_Init(SDL_INIT_VIDEO)) {
        VIPER_LOG_ERROR("platform", "SDL_Init failed: {}", SDL_GetError());
        return;
    }
    SDL_WindowFlags flags =
        SDL_WINDOW_VULKAN | SDL_WINDOW_RESIZABLE | SDL_WINDOW_HIGH_PIXEL_DENSITY;
    if (options.fullscreen) {
        flags |= SDL_WINDOW_FULLSCREEN;
    }
    window_ = SDL_CreateWindow(options.title.c_str(), options.width, options.height, flags);
    if (window_ == nullptr) {
        VIPER_LOG_ERROR("platform", "SDL_CreateWindow failed: {}", SDL_GetError());
        SDL_Quit();
        return;
    }
    VIPER_LOG_INFO("platform", "SDL {}.{}.{}, video driver '{}', window {}x{}{}",
                   SDL_VERSIONNUM_MAJOR(SDL_GetVersion()), SDL_VERSIONNUM_MINOR(SDL_GetVersion()),
                   SDL_VERSIONNUM_MICRO(SDL_GetVersion()), video_driver(), options.width,
                   options.height, options.fullscreen ? " fullscreen" : "");
}

Window::~Window() {
    if (window_ != nullptr) {
        SDL_DestroyWindow(window_);
        SDL_Quit();
    }
}

void Window::pixel_size(std::uint32_t& width, std::uint32_t& height) const {
    int w = 0;
    int h = 0;
    SDL_GetWindowSizeInPixels(window_, &w, &h);
    if ((SDL_GetWindowFlags(window_) & SDL_WINDOW_MINIMIZED) != 0) {
        w = 0;
        h = 0;
    }
    width = static_cast<std::uint32_t>(w > 0 ? w : 0);
    height = static_cast<std::uint32_t>(h > 0 ? h : 0);
}

void Window::toggle_fullscreen() {
    fullscreen_ = !fullscreen_;
    // Borderless desktop fullscreen (no display mode change).
    SDL_SetWindowFullscreenMode(window_, nullptr);
    if (!SDL_SetWindowFullscreen(window_, fullscreen_)) {
        VIPER_LOG_WARN("platform", "fullscreen toggle failed: {}", SDL_GetError());
        fullscreen_ = !fullscreen_;
        return;
    }
    VIPER_LOG_INFO("platform", "fullscreen {}", fullscreen_ ? "on" : "off");
}

std::string Window::video_driver() const {
    const char* d = SDL_GetCurrentVideoDriver();
    return d != nullptr ? d : "none";
}

// --- VulkanDevice -----------------------------------------------------------------

std::uint64_t VulkanDevice::validation_warnings() noexcept {
    return g_validation_warnings.load();
}
std::uint64_t VulkanDevice::validation_errors() noexcept {
    return g_validation_errors.load();
}

VulkanDevice::VulkanDevice(Window& window, const VulkanOptions& options)
    : hooks_(options.hooks), vsync_(options.vsync) {
    const auto get_proc =
        reinterpret_cast<PFN_vkGetInstanceProcAddr>(SDL_Vulkan_GetVkGetInstanceProcAddr());
    if (get_proc == nullptr) {
        VIPER_LOG_ERROR("vk", "no Vulkan loader: {}", SDL_GetError());
        return;
    }
    volkInitializeCustom(get_proc);
    const std::uint32_t loader_version = volkGetInstanceVersion();
    if (loader_version < VK_API_VERSION_1_3) {
        VIPER_LOG_ERROR("vk", "Vulkan 1.3 is required; the loader offers {}",
                        version_text(loader_version));
        return;
    }
    if (!create_instance(window, options.validation)) {
        return;
    }
    if (!SDL_Vulkan_CreateSurface(window.sdl(), instance_, nullptr, &surface_)) {
        VIPER_LOG_ERROR("vk", "cannot create a surface: {}", SDL_GetError());
        return;
    }
    if (!pick_physical_device() || !create_device()) {
        hooks_ = nullptr;
        return;
    }
    hooks_ = nullptr;
}

bool VulkanDevice::create_instance(Window& /*window*/, bool validation) {
    Uint32 sdl_count = 0;
    const char* const* sdl_exts = SDL_Vulkan_GetInstanceExtensions(&sdl_count);
    std::vector<const char*> extensions(sdl_exts, sdl_exts + sdl_count);
    std::vector<const char*> layers;
    bool debug_utils = false;
    if (validation) {
        if (has_layer("VK_LAYER_KHRONOS_validation")) {
            layers.push_back("VK_LAYER_KHRONOS_validation");
        } else {
            VIPER_LOG_WARN("vk",
                           "validation requested but VK_LAYER_KHRONOS_validation is not "
                           "installed");
        }
        if (has_instance_extension(VK_EXT_DEBUG_UTILS_EXTENSION_NAME)) {
            extensions.push_back(VK_EXT_DEBUG_UTILS_EXTENSION_NAME);
            debug_utils = true;
        }
    }

    VkApplicationInfo app{};
    app.sType = VK_STRUCTURE_TYPE_APPLICATION_INFO;
    app.pApplicationName = "Viper";
    app.applicationVersion = VK_MAKE_API_VERSION(0, 0, 1, 0);
    app.pEngineName = "Viper";
    app.engineVersion = VK_MAKE_API_VERSION(0, 0, 1, 0);
    app.apiVersion = VK_API_VERSION_1_3;

    VkDebugUtilsMessengerCreateInfoEXT dbg{};
    dbg.sType = VK_STRUCTURE_TYPE_DEBUG_UTILS_MESSENGER_CREATE_INFO_EXT;
    dbg.messageSeverity = VK_DEBUG_UTILS_MESSAGE_SEVERITY_WARNING_BIT_EXT |
                          VK_DEBUG_UTILS_MESSAGE_SEVERITY_ERROR_BIT_EXT;
    dbg.messageType = VK_DEBUG_UTILS_MESSAGE_TYPE_GENERAL_BIT_EXT |
                      VK_DEBUG_UTILS_MESSAGE_TYPE_VALIDATION_BIT_EXT |
                      VK_DEBUG_UTILS_MESSAGE_TYPE_PERFORMANCE_BIT_EXT;
    dbg.pfnUserCallback = debug_callback;

    VkInstanceCreateInfo ci{};
    ci.sType = VK_STRUCTURE_TYPE_INSTANCE_CREATE_INFO;
    ci.pApplicationInfo = &app;
    ci.enabledExtensionCount = static_cast<std::uint32_t>(extensions.size());
    ci.ppEnabledExtensionNames = extensions.data();
    ci.enabledLayerCount = static_cast<std::uint32_t>(layers.size());
    ci.ppEnabledLayerNames = layers.data();
    if (debug_utils) {
        ci.pNext = &dbg;  // also reports problems during instance creation
    }
    const VkResult created = hooks_ != nullptr ? hooks_->create_instance(ci, instance_)
                                               : vkCreateInstance(&ci, nullptr, &instance_);
    if (const VkResult r = created; r != VK_SUCCESS) {
        VIPER_LOG_ERROR("vk", "vkCreateInstance failed: {}", vk_result_name(r));
        instance_ = VK_NULL_HANDLE;
        return false;
    }
    volkLoadInstance(instance_);
    if (debug_utils) {
        vkCreateDebugUtilsMessengerEXT(instance_, &dbg, nullptr, &messenger_);
    }
    VIPER_LOG_INFO("vk", "instance: loader {}, validation {}",
                   version_text(volkGetInstanceVersion()), layers.empty() ? "off" : "on");
    return true;
}

bool VulkanDevice::pick_physical_device() {
    std::uint32_t n = 0;
    vkEnumeratePhysicalDevices(instance_, &n, nullptr);
    std::vector<VkPhysicalDevice> devices(n);
    vkEnumeratePhysicalDevices(instance_, &n, devices.data());
    if (hooks_ != nullptr) {
        // The headset's GPU (OpenXR) or none: the others cannot drive it.
        const VkPhysicalDevice wanted = hooks_->physical_device(instance_);
        if (wanted != VK_NULL_HANDLE) {
            devices.assign(1, wanted);
        }
    }

    int best_score = -1;
    for (VkPhysicalDevice pd : devices) {
        VkPhysicalDeviceProperties props{};
        vkGetPhysicalDeviceProperties(pd, &props);
        VkPhysicalDeviceVulkan13Features f13{};
        f13.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_VULKAN_1_3_FEATURES;
        VkPhysicalDeviceFeatures2 f2{};
        f2.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_FEATURES_2;
        f2.pNext = &f13;
        vkGetPhysicalDeviceFeatures2(pd, &f2);

        const bool usable = props.apiVersion >= VK_API_VERSION_1_3 && f13.dynamicRendering &&
                            f13.synchronization2 &&
                            has_device_extension(pd, VK_KHR_SWAPCHAIN_EXTENSION_NAME);
        std::uint32_t family = UINT32_MAX;
        if (usable) {
            std::uint32_t qn = 0;
            vkGetPhysicalDeviceQueueFamilyProperties(pd, &qn, nullptr);
            std::vector<VkQueueFamilyProperties> qf(qn);
            vkGetPhysicalDeviceQueueFamilyProperties(pd, &qn, qf.data());
            for (std::uint32_t i = 0; i < qn; ++i) {
                VkBool32 present = VK_FALSE;
                vkGetPhysicalDeviceSurfaceSupportKHR(pd, i, surface_, &present);
                if ((qf[i].queueFlags & VK_QUEUE_GRAPHICS_BIT) != 0 && present == VK_TRUE) {
                    family = i;
                    break;
                }
            }
        }
        VIPER_LOG_DEBUG("vk", "device '{}' (API {}): {}", props.deviceName,
                        version_text(props.apiVersion),
                        usable && family != UINT32_MAX ? "usable" : "not usable");
        if (!usable || family == UINT32_MAX) {
            continue;
        }
        const int score = props.deviceType == VK_PHYSICAL_DEVICE_TYPE_DISCRETE_GPU     ? 3
                          : props.deviceType == VK_PHYSICAL_DEVICE_TYPE_INTEGRATED_GPU ? 2
                                                                                       : 1;
        if (score > best_score) {
            best_score = score;
            physical_ = pd;
            queue_family_ = family;
            device_name_ = props.deviceName;
        }
    }
    if (physical_ == VK_NULL_HANDLE) {
        VIPER_LOG_ERROR("vk",
                        "no GPU with Vulkan 1.3, dynamic rendering, synchronization2 and "
                        "presentation to this window");
        return false;
    }
    VkPhysicalDeviceProperties props{};
    vkGetPhysicalDeviceProperties(physical_, &props);
    vendor_id_ = props.vendorID;
    driver_version_ = props.driverVersion;
    VIPER_LOG_INFO("vk", "device: {} (API {}, driver {:#x})", device_name_,
                   version_text(props.apiVersion), props.driverVersion);
    return true;
}

bool VulkanDevice::create_device() {
    const float priority = 1.0F;
    VkDeviceQueueCreateInfo qci{};
    qci.sType = VK_STRUCTURE_TYPE_DEVICE_QUEUE_CREATE_INFO;
    qci.queueFamilyIndex = queue_family_;
    qci.queueCount = 1;
    qci.pQueuePriorities = &priority;

    // Multiview (one pass for both eyes, DR-10) is required from Vulkan 1.1;
    // anisotropic filtering is used when the GPU has it.
    VkPhysicalDeviceFeatures have{};
    vkGetPhysicalDeviceFeatures(physical_, &have);
    anisotropy_ = have.samplerAnisotropy == VK_TRUE;
    independent_blend_ = have.independentBlend == VK_TRUE;
    pipeline_statistics_ = have.pipelineStatisticsQuery == VK_TRUE;
    storage_extended_ = have.shaderStorageImageExtendedFormats == VK_TRUE;
    VkPhysicalDeviceSubgroupProperties groups{};
    groups.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_SUBGROUP_PROPERTIES;
    VkPhysicalDeviceProperties2 with_groups{};
    with_groups.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_PROPERTIES_2;
    with_groups.pNext = &groups;
    vkGetPhysicalDeviceProperties2(physical_, &with_groups);
    fragment_counts_ = have.fragmentStoresAndAtomics == VK_TRUE &&
                       (groups.supportedStages & VK_SHADER_STAGE_FRAGMENT_BIT) != 0 &&
                       (groups.supportedOperations & VK_SUBGROUP_FEATURE_BALLOT_BIT) != 0;
    texture_bc_ = have.textureCompressionBC == VK_TRUE;
    multi_draw_indirect_ = have.multiDrawIndirect == VK_TRUE;
    draw_indirect_count_ =
        has_device_extension(physical_, VK_KHR_DRAW_INDIRECT_COUNT_EXTENSION_NAME);
    VkPhysicalDeviceVulkan13Features f13{};
    f13.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_VULKAN_1_3_FEATURES;
    f13.dynamicRendering = VK_TRUE;
    f13.synchronization2 = VK_TRUE;
    // GLSL discard compiles to OpDemoteToHelperInvocation for Vulkan 1.3
    // (a required 1.3 feature).
    f13.shaderDemoteToHelperInvocation = VK_TRUE;
    // Descriptor indexing (the renderer's bindless texture table), when the
    // GPU has all of it.
    VkPhysicalDeviceVulkan12Features have12{};
    have12.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_VULKAN_1_2_FEATURES;
    VkPhysicalDeviceFeatures2 have2{};
    have2.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_FEATURES_2;
    have2.pNext = &have12;
    vkGetPhysicalDeviceFeatures2(physical_, &have2);
    bindless_ = have12.runtimeDescriptorArray == VK_TRUE &&
                have12.descriptorBindingPartiallyBound == VK_TRUE &&
                have12.descriptorBindingSampledImageUpdateAfterBind == VK_TRUE &&
                have12.shaderSampledImageArrayNonUniformIndexing == VK_TRUE;
    // The separate descriptor indexing structure, not Vulkan12Features: an
    // OpenXR runtime may add its own 1.2 structures (Monado adds timeline
    // semaphores), which may not sit beside Vulkan12Features.
    VkPhysicalDeviceDescriptorIndexingFeatures fdi{};
    fdi.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_DESCRIPTOR_INDEXING_FEATURES;
    fdi.pNext = &f13;
    fdi.runtimeDescriptorArray = VK_TRUE;
    fdi.descriptorBindingPartiallyBound = VK_TRUE;
    fdi.descriptorBindingSampledImageUpdateAfterBind = VK_TRUE;
    fdi.shaderSampledImageArrayNonUniformIndexing = VK_TRUE;
    VkPhysicalDeviceVulkan11Features f11{};
    f11.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_VULKAN_1_1_FEATURES;
    f11.pNext = bindless_ ? static_cast<void*>(&fdi) : static_cast<void*>(&f13);
    f11.multiview = VK_TRUE;
    VkPhysicalDeviceFragmentShadingRateFeaturesKHR rate{};
    rate.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_FRAGMENT_SHADING_RATE_FEATURES_KHR;
    if (has_device_extension(physical_, VK_KHR_FRAGMENT_SHADING_RATE_EXTENSION_NAME)) {
        have2.pNext = &rate;
        vkGetPhysicalDeviceFeatures2(physical_, &have2);
        VkPhysicalDeviceFragmentShadingRatePropertiesKHR limits{};
        limits.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_FRAGMENT_SHADING_RATE_PROPERTIES_KHR;
        VkPhysicalDeviceProperties2 all{};
        all.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_PROPERTIES_2;
        all.pNext = &limits;
        vkGetPhysicalDeviceProperties2(physical_, &all);
        const VkExtent2D least = limits.minFragmentShadingRateAttachmentTexelSize;
        if (rate.attachmentFragmentShadingRate == VK_TRUE &&
            limits.layeredShadingRateAttachments == VK_TRUE && least.width == least.height) {
            shading_rate_texel_ = least.width;
        }
        rate.primitiveFragmentShadingRate = VK_FALSE;
        rate.pNext = &f11;
    }
    VkPhysicalDeviceFragmentShaderBarycentricFeaturesKHR places{};
    places.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_FRAGMENT_SHADER_BARYCENTRIC_FEATURES_KHR;
    if (has_device_extension(physical_, VK_KHR_FRAGMENT_SHADER_BARYCENTRIC_EXTENSION_NAME)) {
        have2.pNext = &places;
        vkGetPhysicalDeviceFeatures2(physical_, &have2);
        barycentrics_ = places.fragmentShaderBarycentric == VK_TRUE;
    }
    VkPhysicalDeviceFeatures2 f2{};
    f2.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_FEATURES_2;
    f2.pNext = shading_rate_texel_ > 0 ? static_cast<void*>(&rate) : static_cast<void*>(&f11);
    if (barycentrics_) {
        places.pNext = f2.pNext;
        f2.pNext = &places;
    }
    f2.features.samplerAnisotropy = anisotropy_ ? VK_TRUE : VK_FALSE;
    f2.features.independentBlend = independent_blend_ ? VK_TRUE : VK_FALSE;
    // Terrain shadow cache (r8 storage image), when the GPU has it.
    f2.features.shaderStorageImageExtendedFormats = storage_extended_ ? VK_TRUE : VK_FALSE;
    f2.features.pipelineStatisticsQuery = pipeline_statistics_ ? VK_TRUE : VK_FALSE;
    f2.features.fragmentStoresAndAtomics = fragment_counts_ ? VK_TRUE : VK_FALSE;
    f2.features.textureCompressionBC = texture_bc_ ? VK_TRUE : VK_FALSE;
    f2.features.multiDrawIndirect = multi_draw_indirect_ ? VK_TRUE : VK_FALSE;

    std::vector<const char*> extensions{VK_KHR_SWAPCHAIN_EXTENSION_NAME};
    if (draw_indirect_count_) {
        extensions.push_back(VK_KHR_DRAW_INDIRECT_COUNT_EXTENSION_NAME);
    }
    if (shading_rate_texel_ > 0) {
        extensions.push_back(VK_KHR_FRAGMENT_SHADING_RATE_EXTENSION_NAME);
    }
    if (barycentrics_) {
        extensions.push_back(VK_KHR_FRAGMENT_SHADER_BARYCENTRIC_EXTENSION_NAME);
    }
    memory_budget_ = has_device_extension(physical_, VK_EXT_MEMORY_BUDGET_EXTENSION_NAME);
    if (memory_budget_) {
        extensions.push_back(VK_EXT_MEMORY_BUDGET_EXTENSION_NAME);
    }
    VkDeviceCreateInfo ci{};
    ci.sType = VK_STRUCTURE_TYPE_DEVICE_CREATE_INFO;
    ci.pNext = &f2;
    ci.queueCreateInfoCount = 1;
    ci.pQueueCreateInfos = &qci;
    ci.enabledExtensionCount = static_cast<std::uint32_t>(extensions.size());
    ci.ppEnabledExtensionNames = extensions.data();
    const VkResult created = hooks_ != nullptr ? hooks_->create_device(physical_, ci, device_)
                                               : vkCreateDevice(physical_, &ci, nullptr, &device_);
    if (const VkResult r = created; r != VK_SUCCESS) {
        VIPER_LOG_ERROR("vk", "vkCreateDevice failed: {}", vk_result_name(r));
        device_ = VK_NULL_HANDLE;
        return false;
    }
    volkLoadDevice(device_);
    vkGetDeviceQueue(device_, queue_family_, 0, &queue_);
    return true;
}

VulkanDevice::~VulkanDevice() {
    if (device_ != VK_NULL_HANDLE) {
        vkDeviceWaitIdle(device_);
        vkDestroyDevice(device_, nullptr);
    }
    if (surface_ != VK_NULL_HANDLE) {
        vkDestroySurfaceKHR(instance_, surface_, nullptr);
    }
    if (messenger_ != VK_NULL_HANDLE) {
        vkDestroyDebugUtilsMessengerEXT(instance_, messenger_, nullptr);
    }
    if (instance_ != VK_NULL_HANDLE) {
        vkDestroyInstance(instance_, nullptr);
    }
    if (g_validation_errors.load() != 0 || g_validation_warnings.load() != 0) {
        VIPER_LOG_WARN("vk", "validation: {} error(s), {} warning(s) this session",
                       g_validation_errors.load(), g_validation_warnings.load());
    }
}

// --- Swapchain --------------------------------------------------------------------

bool Swapchain::create(std::uint32_t width, std::uint32_t height) {
    VkDevice device = dev_.device();
    VkPhysicalDevice pd = dev_.physical();
    VkSurfaceKHR surface = dev_.surface();
    vkDeviceWaitIdle(device);

    VkSurfaceCapabilitiesKHR caps{};
    vkGetPhysicalDeviceSurfaceCapabilitiesKHR(pd, surface, &caps);

    std::uint32_t n = 0;
    vkGetPhysicalDeviceSurfaceFormatsKHR(pd, surface, &n, nullptr);
    std::vector<VkSurfaceFormatKHR> formats(n);
    vkGetPhysicalDeviceSurfaceFormatsKHR(pd, surface, &n, formats.data());
    if (formats.empty()) {
        VIPER_LOG_ERROR("vk", "surface reports no formats");
        return false;
    }
    VkSurfaceFormatKHR chosen = formats[0];
    for (const VkFormat want : {VK_FORMAT_B8G8R8A8_SRGB, VK_FORMAT_R8G8B8A8_SRGB}) {
        const auto it = std::find_if(formats.begin(), formats.end(), [want](const auto& f) {
            return f.format == want && f.colorSpace == VK_COLOR_SPACE_SRGB_NONLINEAR_KHR;
        });
        if (it != formats.end()) {
            chosen = *it;
            break;
        }
    }

    vkGetPhysicalDeviceSurfacePresentModesKHR(pd, surface, &n, nullptr);
    std::vector<VkPresentModeKHR> modes(n);
    vkGetPhysicalDeviceSurfacePresentModesKHR(pd, surface, &n, modes.data());
    VkPresentModeKHR mode = VK_PRESENT_MODE_FIFO_KHR;  // always available, vsync
    if (!dev_.vsync()) {
        for (const VkPresentModeKHR want :
             {VK_PRESENT_MODE_MAILBOX_KHR, VK_PRESENT_MODE_IMMEDIATE_KHR}) {
            if (std::find(modes.begin(), modes.end(), want) != modes.end()) {
                mode = want;
                break;
            }
        }
    }

    VkExtent2D extent = caps.currentExtent;
    if (extent.width == UINT32_MAX) {
        extent.width = std::clamp(width, caps.minImageExtent.width, caps.maxImageExtent.width);
        extent.height = std::clamp(height, caps.minImageExtent.height, caps.maxImageExtent.height);
    }
    if (extent.width == 0 || extent.height == 0) {
        return false;  // minimised
    }
    std::uint32_t count = caps.minImageCount + 1;
    if (caps.maxImageCount != 0 && count > caps.maxImageCount) {
        count = caps.maxImageCount;
    }

    VkSwapchainCreateInfoKHR ci{};
    ci.sType = VK_STRUCTURE_TYPE_SWAPCHAIN_CREATE_INFO_KHR;
    ci.surface = surface;
    ci.minImageCount = count;
    ci.imageFormat = chosen.format;
    ci.imageColorSpace = chosen.colorSpace;
    ci.imageExtent = extent;
    ci.imageArrayLayers = 1;
    // Copies out of the swapchain are for screenshots, where supported.
    transfer_src_ = (caps.supportedUsageFlags & VK_IMAGE_USAGE_TRANSFER_SRC_BIT) != 0;
    ci.imageUsage =
        VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_TRANSFER_DST_BIT |
        (transfer_src_ ? VkImageUsageFlags{VK_IMAGE_USAGE_TRANSFER_SRC_BIT} : VkImageUsageFlags{0});
    ci.imageSharingMode = VK_SHARING_MODE_EXCLUSIVE;
    ci.preTransform = caps.currentTransform;
    ci.compositeAlpha = (caps.supportedCompositeAlpha & VK_COMPOSITE_ALPHA_OPAQUE_BIT_KHR) != 0
                            ? VK_COMPOSITE_ALPHA_OPAQUE_BIT_KHR
                            : VK_COMPOSITE_ALPHA_INHERIT_BIT_KHR;
    ci.presentMode = mode;
    ci.clipped = VK_TRUE;
    ci.oldSwapchain = swapchain_;

    VkSwapchainKHR created = VK_NULL_HANDLE;
    if (const VkResult r = vkCreateSwapchainKHR(device, &ci, nullptr, &created); r != VK_SUCCESS) {
        VIPER_LOG_ERROR("vk", "vkCreateSwapchainKHR failed: {}", vk_result_name(r));
        return false;
    }
    destroy();  // the old one, now retired
    swapchain_ = created;
    format_ = chosen.format;
    extent_ = extent;
    present_mode_ = mode;
    min_image_count_ = caps.minImageCount < 2 ? 2 : caps.minImageCount;

    vkGetSwapchainImagesKHR(device, swapchain_, &n, nullptr);
    images_.resize(n);
    vkGetSwapchainImagesKHR(device, swapchain_, &n, images_.data());
    views_.resize(n);
    render_done_.resize(n);
    for (std::uint32_t i = 0; i < n; ++i) {
        VkImageViewCreateInfo vi{};
        vi.sType = VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO;
        vi.image = images_[i];
        vi.viewType = VK_IMAGE_VIEW_TYPE_2D;
        vi.format = format_;
        vi.subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};
        vkCreateImageView(device, &vi, nullptr, &views_[i]);
        VkSemaphoreCreateInfo si{};
        si.sType = VK_STRUCTURE_TYPE_SEMAPHORE_CREATE_INFO;
        vkCreateSemaphore(device, &si, nullptr, &render_done_[i]);
    }
    VIPER_LOG_INFO("vk", "swapchain {}x{}, {} images, format {}, present mode {}", extent_.width,
                   extent_.height, n, static_cast<int>(format_),
                   mode == VK_PRESENT_MODE_FIFO_KHR      ? "fifo (vsync)"
                   : mode == VK_PRESENT_MODE_MAILBOX_KHR ? "mailbox"
                                                         : "immediate");
    return true;
}

void Swapchain::destroy() {
    VkDevice device = dev_.device();
    if (device == VK_NULL_HANDLE) {
        return;
    }
    for (VkSemaphore s : render_done_) {
        vkDestroySemaphore(device, s, nullptr);
    }
    for (VkImageView v : views_) {
        vkDestroyImageView(device, v, nullptr);
    }
    render_done_.clear();
    views_.clear();
    images_.clear();
    if (swapchain_ != VK_NULL_HANDLE) {
        vkDestroySwapchainKHR(device, swapchain_, nullptr);
        swapchain_ = VK_NULL_HANDLE;
    }
}

}  // namespace viper::platform
