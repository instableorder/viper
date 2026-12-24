// OpenXR runtime, session and frame loop (see xr.hpp).
//
// Sources: the OpenXR 1.0 specification (Khronos, Apache-2.0 headers),
// chapters on instance, system, session lifecycle, view configurations,
// swapchains, frame submission and XR_KHR_vulkan_enable2.
#include <viper/core/log.hpp>
#include <viper/platform/platform.hpp>
#include <viper/xr/xr.hpp>

#include <volk.h>  // before OpenXR's platform header, which uses Vulkan's types
#define XR_USE_GRAPHICS_API_VULKAN
// The clock conversion extensions; their OS time types stay opaque here
// (platform::OsTimestamp), so no time header is needed (DR-02 source rules).
#if defined(_WIN32)
#ifndef NOMINMAX
#define NOMINMAX
#endif
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <unknwn.h>   // IUnknown, which the Win32 part of openxr_platform.h names
#include <windows.h>  // LARGE_INTEGER
#define XR_USE_PLATFORM_WIN32
#else
#define XR_USE_TIMESPEC  // the prototypes take a struct timespec*, never dereferenced here
#endif
#include <SDL3/SDL_loadso.h>
#include <algorithm>
#include <cmath>
#include <cstring>
#include <openxr/openxr.h>
#include <openxr/openxr_platform.h>
#include <span>
#include <string_view>

namespace viper::xr {

namespace {

// Loader entry point and every function used, loaded through it.
#define VIPER_XR_GLOBAL_FUNCTIONS(X)          \
    X(xrEnumerateInstanceExtensionProperties) \
    X(xrCreateInstance)
#define VIPER_XR_INSTANCE_FUNCTIONS(X)     \
    X(xrDestroyInstance)                   \
    X(xrGetInstanceProperties)             \
    X(xrResultToString)                    \
    X(xrGetSystem)                         \
    X(xrGetSystemProperties)               \
    X(xrEnumerateViewConfigurationViews)   \
    X(xrEnumerateEnvironmentBlendModes)    \
    X(xrCreateSession)                     \
    X(xrDestroySession)                    \
    X(xrBeginSession)                      \
    X(xrEndSession)                        \
    X(xrRequestExitSession)                \
    X(xrPollEvent)                         \
    X(xrCreateReferenceSpace)              \
    X(xrDestroySpace)                      \
    X(xrEnumerateSwapchainFormats)         \
    X(xrCreateSwapchain)                   \
    X(xrDestroySwapchain)                  \
    X(xrEnumerateSwapchainImages)          \
    X(xrAcquireSwapchainImage)             \
    X(xrWaitSwapchainImage)                \
    X(xrReleaseSwapchainImage)             \
    X(xrWaitFrame)                         \
    X(xrBeginFrame)                        \
    X(xrEndFrame)                          \
    X(xrLocateViews)                       \
    X(xrGetVulkanGraphicsRequirements2KHR) \
    X(xrCreateVulkanInstanceKHR)           \
    X(xrGetVulkanGraphicsDevice2KHR)       \
    X(xrCreateVulkanDeviceKHR)

struct Api {
    SDL_SharedObject* library = nullptr;
    PFN_xrGetInstanceProcAddr xrGetInstanceProcAddr = nullptr;
#define VIPER_XR_DECLARE(name) PFN_##name name = nullptr;
    VIPER_XR_GLOBAL_FUNCTIONS(VIPER_XR_DECLARE)
    VIPER_XR_INSTANCE_FUNCTIONS(VIPER_XR_DECLARE)
#undef VIPER_XR_DECLARE
};

// An OpenXR structure with its type set and everything else zero.
template <typename T>
T make(XrStructureType type) {
    T v{};
    v.type = type;
    return v;
}

constexpr XrViewConfigurationType kViewConfig = XR_VIEW_CONFIGURATION_TYPE_PRIMARY_STEREO;

bool open_loader(Api& api) {
#if defined(_WIN32)
    const char* const names[] = {"openxr_loader.dll"};
#elif defined(__APPLE__)
    const char* const names[] = {"libopenxr_loader.dylib"};
#else
    const char* const names[] = {"libopenxr_loader.so.1", "libopenxr_loader.so"};
#endif
    for (const char* n : names) {
        api.library = SDL_LoadObject(n);
        if (api.library != nullptr) {
            break;
        }
    }
    if (api.library == nullptr) {
        VIPER_LOG_ERROR("xr",
                        "no OpenXR loader ({}); install it (Arch: openxr, Ubuntu: "
                        "libopenxr-loader1; Windows: openxr_loader.dll next to viper.exe)",
                        names[0]);
        return false;
    }
    api.xrGetInstanceProcAddr = reinterpret_cast<PFN_xrGetInstanceProcAddr>(
        SDL_LoadFunction(api.library, "xrGetInstanceProcAddr"));
    if (api.xrGetInstanceProcAddr == nullptr) {
        VIPER_LOG_ERROR("xr", "the OpenXR loader has no xrGetInstanceProcAddr");
        return false;
    }
    bool ok = true;
#define VIPER_XR_LOAD(name)                                                            \
    if (api.xrGetInstanceProcAddr(XR_NULL_HANDLE, #name,                               \
                                  reinterpret_cast<PFN_xrVoidFunction*>(&api.name)) != \
        XR_SUCCESS) {                                                                  \
        ok = false;                                                                    \
    }
    VIPER_XR_GLOBAL_FUNCTIONS(VIPER_XR_LOAD)
#undef VIPER_XR_LOAD
    return ok;
}

bool load_instance_functions(Api& api, XrInstance instance) {
    bool ok = true;
#define VIPER_XR_LOAD(name)                                                                     \
    if (api.xrGetInstanceProcAddr(                                                              \
            instance, #name, reinterpret_cast<PFN_xrVoidFunction*>(&api.name)) != XR_SUCCESS) { \
        VIPER_LOG_ERROR("xr", "the runtime has no {}", #name);                                  \
        ok = false;                                                                             \
    }
    VIPER_XR_INSTANCE_FUNCTIONS(VIPER_XR_LOAD)
#undef VIPER_XR_LOAD
    return ok;
}

const char* state_name(XrSessionState s) {
    switch (s) {
        case XR_SESSION_STATE_IDLE: return "idle";
        case XR_SESSION_STATE_READY: return "ready";
        case XR_SESSION_STATE_SYNCHRONIZED: return "synchronized";
        case XR_SESSION_STATE_VISIBLE: return "visible";
        case XR_SESSION_STATE_FOCUSED: return "focused";
        case XR_SESSION_STATE_STOPPING: return "stopping";
        case XR_SESSION_STATE_LOSS_PENDING: return "loss pending";
        case XR_SESSION_STATE_EXITING: return "exiting";
        default: return "unknown";
    }
}

Pose to_pose(const XrPosef& p) {
    Pose out;
    const auto d = [](float f) { return static_cast<double>(f); };
    out.orientation = {d(p.orientation.x), d(p.orientation.y), d(p.orientation.z),
                       d(p.orientation.w)};
    out.position = {d(p.position.x), d(p.position.y), d(p.position.z)};
    return out;
}

XrPosef to_xr(const Pose& p) {
    XrPosef out{};
    out.orientation = {static_cast<float>(p.orientation[0]), static_cast<float>(p.orientation[1]),
                       static_cast<float>(p.orientation[2]), static_cast<float>(p.orientation[3])};
    out.position = {static_cast<float>(p.position[0]), static_cast<float>(p.position[1]),
                    static_cast<float>(p.position[2])};
    return out;
}

XrFovf to_xr(const FovTan& f) {
    return {static_cast<float>(-std::atan(f.left)), static_cast<float>(std::atan(f.right)),
            static_cast<float>(std::atan(f.up)), static_cast<float>(-std::atan(f.down))};
}

}  // namespace

// --- Runtime -------------------------------------------------------------------------

#if defined(_WIN32)
constexpr const char* kClockExtension =
    XR_KHR_WIN32_CONVERT_PERFORMANCE_COUNTER_TIME_EXTENSION_NAME;
#else
constexpr const char* kClockExtension = XR_KHR_CONVERT_TIMESPEC_TIME_EXTENSION_NAME;
#endif

struct Runtime::Impl final : platform::VulkanHooks {
    Api api;
    XrInstance instance = XR_NULL_HANDLE;
    XrSystemId system = XR_NULL_SYSTEM_ID;
    // XrTime -> the OS clock behind platform::monotonic_ns() (null when the
    // runtime lacks the extension).
#if defined(_WIN32)
    PFN_xrConvertTimeToWin32PerformanceCounterKHR to_os_clock = nullptr;
#else
    PFN_xrConvertTimeToTimespecTimeKHR to_os_clock = nullptr;
#endif

    // Null when the runtime lacks XR_KHR_visibility_mask.
    PFN_xrGetVisibilityMaskKHR get_visibility_mask = nullptr;

    // The monotonic_ns() time of an XrTime, or 0 when it cannot be converted.
    [[nodiscard]] std::uint64_t monotonic_ns(XrTime t) const {
        if (to_os_clock == nullptr) {
            return 0;
        }
        platform::OsTimestamp os;
#if defined(_WIN32)
        auto* out = static_cast<LARGE_INTEGER*>(os.data());
#else
        auto* out = static_cast<struct timespec*>(os.data());
#endif
        if (XR_FAILED(to_os_clock(instance, t, out))) {
            return 0;
        }
        return platform::monotonic_ns(os);
    }

    [[nodiscard]] std::string result(XrResult r) const {
        char buf[XR_MAX_RESULT_STRING_SIZE] = {};
        if (api.xrResultToString != nullptr && instance != XR_NULL_HANDLE &&
            api.xrResultToString(instance, r, buf) == XR_SUCCESS) {
            return buf;
        }
        return std::to_string(static_cast<int>(r));
    }

    bool check(XrResult r, std::string_view what) const {
        if (XR_FAILED(r)) {
            VIPER_LOG_ERROR("xr", "{}: {}", what, result(r));
            return false;
        }
        return true;
    }

    VkResult create_instance(const VkInstanceCreateInfo& info, VkInstance& out) override {
        // Required before the runtime makes Vulkan objects.
        auto req =
            make<XrGraphicsRequirementsVulkan2KHR>(XR_TYPE_GRAPHICS_REQUIREMENTS_VULKAN2_KHR);
        if (!check(api.xrGetVulkanGraphicsRequirements2KHR(instance, system, &req),
                   "xrGetVulkanGraphicsRequirements2KHR")) {
            return VK_ERROR_INITIALIZATION_FAILED;
        }
        VIPER_LOG_INFO("xr", "runtime wants Vulkan {}.{} to {}.{}",
                       XR_VERSION_MAJOR(req.minApiVersionSupported),
                       XR_VERSION_MINOR(req.minApiVersionSupported),
                       XR_VERSION_MAJOR(req.maxApiVersionSupported),
                       XR_VERSION_MINOR(req.maxApiVersionSupported));
        auto ci = make<XrVulkanInstanceCreateInfoKHR>(XR_TYPE_VULKAN_INSTANCE_CREATE_INFO_KHR);
        ci.systemId = system;
        ci.pfnGetInstanceProcAddr = vkGetInstanceProcAddr;
        ci.vulkanCreateInfo = &info;
        VkResult vr = VK_SUCCESS;
        if (!check(api.xrCreateVulkanInstanceKHR(instance, &ci, &out, &vr),
                   "xrCreateVulkanInstanceKHR")) {
            return VK_ERROR_INITIALIZATION_FAILED;
        }
        return vr;
    }

    VkPhysicalDevice physical_device(VkInstance vk_instance) override {
        auto gi =
            make<XrVulkanGraphicsDeviceGetInfoKHR>(XR_TYPE_VULKAN_GRAPHICS_DEVICE_GET_INFO_KHR);
        gi.systemId = system;
        gi.vulkanInstance = vk_instance;
        VkPhysicalDevice pd = VK_NULL_HANDLE;
        if (!check(api.xrGetVulkanGraphicsDevice2KHR(instance, &gi, &pd),
                   "xrGetVulkanGraphicsDevice2KHR")) {
            return VK_NULL_HANDLE;
        }
        return pd;
    }

    VkResult create_device(VkPhysicalDevice physical, const VkDeviceCreateInfo& info,
                           VkDevice& out) override {
        auto ci = make<XrVulkanDeviceCreateInfoKHR>(XR_TYPE_VULKAN_DEVICE_CREATE_INFO_KHR);
        ci.systemId = system;
        ci.pfnGetInstanceProcAddr = vkGetInstanceProcAddr;
        ci.vulkanPhysicalDevice = physical;
        ci.vulkanCreateInfo = &info;
        VkResult vr = VK_SUCCESS;
        if (!check(api.xrCreateVulkanDeviceKHR(instance, &ci, &out, &vr),
                   "xrCreateVulkanDeviceKHR")) {
            return VK_ERROR_INITIALIZATION_FAILED;
        }
        return vr;
    }
};

Runtime::Runtime() : impl_(std::make_unique<Impl>()) {}

Runtime::~Runtime() {
    if (impl_->instance != XR_NULL_HANDLE) {
        impl_->api.xrDestroyInstance(impl_->instance);
    }
    if (impl_->api.library != nullptr) {
        SDL_UnloadObject(impl_->api.library);
    }
}

platform::VulkanHooks& Runtime::vulkan_hooks() noexcept {
    return *impl_;
}

std::unique_ptr<Runtime> Runtime::create(bool debug) {
    std::unique_ptr<Runtime> rt{new Runtime()};
    Impl& x = *rt->impl_;
    Api& api = x.api;
    if (!open_loader(api)) {
        return nullptr;
    }

    std::uint32_t n = 0;
    if (!x.check(api.xrEnumerateInstanceExtensionProperties(nullptr, 0, &n, nullptr),
                 "xrEnumerateInstanceExtensionProperties")) {
        VIPER_LOG_ERROR("xr",
                        "is an OpenXR runtime installed and active (SteamVR: Settings > "
                        "OpenXR > Set SteamVR as OpenXR runtime)?");
        return nullptr;
    }
    std::vector<XrExtensionProperties> exts(
        n, make<XrExtensionProperties>(XR_TYPE_EXTENSION_PROPERTIES));
    api.xrEnumerateInstanceExtensionProperties(nullptr, n, &n, exts.data());
    bool vulkan2 = false;
    bool clock = false;
    bool visibility_mask = false;
    for (const XrExtensionProperties& e : exts) {
        if (debug) {
            VIPER_LOG_INFO("xr", "extension {} v{}", e.extensionName, e.extensionVersion);
        }
        vulkan2 =
            vulkan2 || std::strcmp(e.extensionName, XR_KHR_VULKAN_ENABLE2_EXTENSION_NAME) == 0;
        clock = clock || std::strcmp(e.extensionName, kClockExtension) == 0;
        visibility_mask = visibility_mask ||
                          std::strcmp(e.extensionName, XR_KHR_VISIBILITY_MASK_EXTENSION_NAME) == 0;
    }
    if (!vulkan2) {
        VIPER_LOG_ERROR("xr", "the OpenXR runtime has no {}", XR_KHR_VULKAN_ENABLE2_EXTENSION_NAME);
        return nullptr;
    }

    std::vector<const char*> enabled{XR_KHR_VULKAN_ENABLE2_EXTENSION_NAME};
    if (clock) {
        enabled.push_back(kClockExtension);
    }
    if (visibility_mask) {
        enabled.push_back(XR_KHR_VISIBILITY_MASK_EXTENSION_NAME);
    }
    auto ci = make<XrInstanceCreateInfo>(XR_TYPE_INSTANCE_CREATE_INFO);
    constexpr char kName[] = "Viper";
    static_assert(sizeof(kName) <= XR_MAX_APPLICATION_NAME_SIZE);
    std::memcpy(ci.applicationInfo.applicationName, kName, sizeof(kName));
    ci.applicationInfo.applicationVersion = 1;
    std::memcpy(ci.applicationInfo.engineName, kName, sizeof(kName));
    ci.applicationInfo.engineVersion = 1;
    // OpenXR 1.0: what SteamVR offers (2.19); 1.1 runtimes accept it too.
    ci.applicationInfo.apiVersion = XR_MAKE_VERSION(1, 0, 0);
    ci.enabledExtensionCount = static_cast<std::uint32_t>(enabled.size());
    ci.enabledExtensionNames = enabled.data();
    if (!x.check(api.xrCreateInstance(&ci, &x.instance), "xrCreateInstance")) {
        x.instance = XR_NULL_HANDLE;
        return nullptr;
    }
    if (!load_instance_functions(api, x.instance)) {
        return nullptr;
    }
    if (clock) {
#if defined(_WIN32)
        const char* const fn = "xrConvertTimeToWin32PerformanceCounterKHR";
#else
        const char* const fn = "xrConvertTimeToTimespecTimeKHR";
#endif
        if (XR_FAILED(api.xrGetInstanceProcAddr(
                x.instance, fn, reinterpret_cast<PFN_xrVoidFunction*>(&x.to_os_clock)))) {
            x.to_os_clock = nullptr;
        }
    }
    if (x.to_os_clock == nullptr) {
        VIPER_LOG_WARN("xr", "the runtime has no {}: display times are estimated", kClockExtension);
    }
    if (visibility_mask && XR_FAILED(api.xrGetInstanceProcAddr(
                               x.instance, "xrGetVisibilityMaskKHR",
                               reinterpret_cast<PFN_xrVoidFunction*>(&x.get_visibility_mask)))) {
        x.get_visibility_mask = nullptr;
    }
    auto ip = make<XrInstanceProperties>(XR_TYPE_INSTANCE_PROPERTIES);
    if (XR_SUCCEEDED(api.xrGetInstanceProperties(x.instance, &ip))) {
        rt->runtime_name_ = std::string{ip.runtimeName} + " " +
                            std::to_string(XR_VERSION_MAJOR(ip.runtimeVersion)) + "." +
                            std::to_string(XR_VERSION_MINOR(ip.runtimeVersion)) + "." +
                            std::to_string(XR_VERSION_PATCH(ip.runtimeVersion));
    }

    auto si = make<XrSystemGetInfo>(XR_TYPE_SYSTEM_GET_INFO);
    si.formFactor = XR_FORM_FACTOR_HEAD_MOUNTED_DISPLAY;
    const XrResult sr = api.xrGetSystem(x.instance, &si, &x.system);
    if (XR_FAILED(sr)) {
        VIPER_LOG_ERROR("xr",
                        "no headset from {}: {} (is it connected and is the runtime running?)",
                        rt->runtime_name_, x.result(sr));
        return nullptr;
    }
    auto sp = make<XrSystemProperties>(XR_TYPE_SYSTEM_PROPERTIES);
    if (XR_SUCCEEDED(api.xrGetSystemProperties(x.instance, x.system, &sp))) {
        rt->system_name_ = sp.systemName;
    }
    VIPER_LOG_INFO("xr", "runtime {}, headset '{}'", rt->runtime_name_, rt->system_name_);
    return rt;
}

// --- Session -------------------------------------------------------------------------

struct Session::Impl {
    Runtime::Impl* rt = nullptr;
    VkDevice device = VK_NULL_HANDLE;
    XrSession session = XR_NULL_HANDLE;
    XrSpace space = XR_NULL_HANDLE;
    XrSessionState state = XR_SESSION_STATE_UNKNOWN;
    bool running = false;  // between xrBeginSession and xrEndSession
    bool exit = false;
    VkFormat format = VK_FORMAT_UNDEFINED;
    VkExtent2D extent{};
    struct Eye {
        XrSwapchain swapchain = XR_NULL_HANDLE;
        std::vector<VkImage> images;
        std::vector<VkImageView> views;
        std::uint32_t acquired = UINT32_MAX;  // image index this frame
    };
    std::array<Eye, 2> eyes{};
    HiddenMesh hidden;

    void read_hidden_mesh();
    [[nodiscard]] const Api& api() const { return rt->api; }
    bool check(XrResult r, std::string_view what) const { return rt->check(r, what); }
};

void Session::Impl::read_hidden_mesh() {
    std::array<std::vector<TangentPoint>, 2> mesh;
    for (std::uint32_t eye = 0; eye < 2 && rt->get_visibility_mask != nullptr; ++eye) {
        const auto get = [&](XrVisibilityMaskKHR& m) {
            return check(
                rt->get_visibility_mask(session, kViewConfig, eye,
                                        XR_VISIBILITY_MASK_TYPE_HIDDEN_TRIANGLE_MESH_KHR, &m),
                "xrGetVisibilityMaskKHR");
        };
        auto m = make<XrVisibilityMaskKHR>(XR_TYPE_VISIBILITY_MASK_KHR);
        if (!get(m) || m.vertexCountOutput == 0 || m.indexCountOutput == 0) {
            continue;
        }
        std::vector<XrVector2f> vertices(m.vertexCountOutput);
        std::vector<std::uint32_t> indices(m.indexCountOutput);
        m.vertexCapacityInput = m.vertexCountOutput;
        m.vertices = vertices.data();
        m.indexCapacityInput = m.indexCountOutput;
        m.indices = indices.data();
        if (!get(m)) {
            continue;
        }
        // Whole triangles with valid corners only: a wrong one would hide part of
        // the view, or shift the other eye's.
        const std::size_t vertex_count =
            std::min<std::size_t>(vertices.size(), m.vertexCountOutput);
        const std::size_t index_count = std::min<std::size_t>(indices.size(), m.indexCountOutput);
        for (std::size_t t = 0; t + 2 < index_count; t += 3) {
            const std::span<const std::uint32_t> corners{&indices[t], 3};
            if (std::any_of(corners.begin(), corners.end(),
                            [&](std::uint32_t i) { return i >= vertex_count; })) {
                continue;
            }
            for (const std::uint32_t i : corners) {
                mesh[eye].push_back({vertices[i].x, vertices[i].y});
            }
        }
    }
    if (mesh[0].empty() && mesh[1].empty()) {
        VIPER_LOG_INFO("xr", "no hidden-area mask: {}",
                       rt->get_visibility_mask == nullptr
                           ? "the runtime has no " XR_KHR_VISIBILITY_MASK_EXTENSION_NAME
                           : "the runtime gives none");
    }
    if (mesh != hidden.eyes) {
        hidden.eyes = std::move(mesh);
        ++hidden.revision;
    }
}

Session::Session() : impl_(std::make_unique<Impl>()) {}

Session::~Session() {
    Impl& s = *impl_;
    if (s.device != VK_NULL_HANDLE) {
        vkDeviceWaitIdle(s.device);
    }
    for (Impl::Eye& e : s.eyes) {
        for (VkImageView v : e.views) {
            vkDestroyImageView(s.device, v, nullptr);
        }
        if (e.swapchain != XR_NULL_HANDLE) {
            s.api().xrDestroySwapchain(e.swapchain);
        }
    }
    if (s.space != XR_NULL_HANDLE) {
        s.api().xrDestroySpace(s.space);
    }
    if (s.session != XR_NULL_HANDLE) {
        // Destroying a running session ends it (xrEndSession is only for
        // the stopping state).
        s.api().xrDestroySession(s.session);
    }
}

std::unique_ptr<Session> Session::create(Runtime& runtime, platform::VulkanDevice& device) {
    std::unique_ptr<Session> out{new Session()};
    Impl& s = *out->impl_;
    s.rt = runtime.impl_.get();
    s.device = device.device();
    const Api& api = s.api();
    const XrInstance instance = s.rt->instance;

    auto binding = make<XrGraphicsBindingVulkan2KHR>(XR_TYPE_GRAPHICS_BINDING_VULKAN2_KHR);
    binding.instance = device.instance();
    binding.physicalDevice = device.physical();
    binding.device = device.device();
    binding.queueFamilyIndex = device.queue_family();
    binding.queueIndex = 0;
    auto sci = make<XrSessionCreateInfo>(XR_TYPE_SESSION_CREATE_INFO);
    sci.next = &binding;
    sci.systemId = s.rt->system;
    if (!s.check(api.xrCreateSession(instance, &sci, &s.session), "xrCreateSession")) {
        s.session = XR_NULL_HANDLE;
        return nullptr;
    }

    // Seated: LOCAL space, origin at the head's position when the user last
    // recentred in the runtime.
    auto rci = make<XrReferenceSpaceCreateInfo>(XR_TYPE_REFERENCE_SPACE_CREATE_INFO);
    rci.referenceSpaceType = XR_REFERENCE_SPACE_TYPE_LOCAL;
    rci.poseInReferenceSpace.orientation.w = 1.0F;
    if (!s.check(api.xrCreateReferenceSpace(s.session, &rci, &s.space), "xrCreateReferenceSpace")) {
        s.space = XR_NULL_HANDLE;
        return nullptr;
    }

    std::uint32_t n = 0;
    api.xrEnumerateViewConfigurationViews(instance, s.rt->system, kViewConfig, 0, &n, nullptr);
    std::vector<XrViewConfigurationView> views(
        n, make<XrViewConfigurationView>(XR_TYPE_VIEW_CONFIGURATION_VIEW));
    if (n != 2 || !s.check(api.xrEnumerateViewConfigurationViews(instance, s.rt->system,
                                                                 kViewConfig, n, &n, views.data()),
                           "xrEnumerateViewConfigurationViews")) {
        VIPER_LOG_ERROR("xr", "the headset has no stereo view configuration");
        return nullptr;
    }
    s.extent = {views[0].recommendedImageRectWidth, views[0].recommendedImageRectHeight};
    VIPER_LOG_INFO("xr", "eye image {}x{} recommended (max {}x{})", s.extent.width, s.extent.height,
                   views[0].maxImageRectWidth, views[0].maxImageRectHeight);

    // sRGB 8-bit colour: the tonemap pass writes linear values and the GPU
    // encodes them, as for the window.
    api.xrEnumerateSwapchainFormats(s.session, 0, &n, nullptr);
    std::vector<std::int64_t> formats(n);
    api.xrEnumerateSwapchainFormats(s.session, n, &n, formats.data());
    for (const VkFormat want : {VK_FORMAT_R8G8B8A8_SRGB, VK_FORMAT_B8G8R8A8_SRGB}) {
        if (std::find(formats.begin(), formats.end(), static_cast<std::int64_t>(want)) !=
            formats.end()) {
            s.format = want;
            break;
        }
    }
    if (s.format == VK_FORMAT_UNDEFINED) {
        VIPER_LOG_ERROR("xr", "the runtime offers no 8-bit sRGB swapchain format");
        return nullptr;
    }

    for (std::uint32_t e = 0; e < 2; ++e) {
        Impl::Eye& eye = s.eyes[e];
        auto ci = make<XrSwapchainCreateInfo>(XR_TYPE_SWAPCHAIN_CREATE_INFO);
        // Transfer source: the window mirrors the left eye with a blit.
        ci.usageFlags =
            XR_SWAPCHAIN_USAGE_COLOR_ATTACHMENT_BIT | XR_SWAPCHAIN_USAGE_TRANSFER_SRC_BIT;
        ci.format = static_cast<std::int64_t>(s.format);
        ci.sampleCount = 1;
        ci.width = s.extent.width;
        ci.height = s.extent.height;
        ci.faceCount = 1;
        ci.arraySize = 1;
        ci.mipCount = 1;
        if (!s.check(api.xrCreateSwapchain(s.session, &ci, &eye.swapchain), "xrCreateSwapchain")) {
            eye.swapchain = XR_NULL_HANDLE;
            return nullptr;
        }
        api.xrEnumerateSwapchainImages(eye.swapchain, 0, &n, nullptr);
        std::vector<XrSwapchainImageVulkan2KHR> images(
            n, make<XrSwapchainImageVulkan2KHR>(XR_TYPE_SWAPCHAIN_IMAGE_VULKAN2_KHR));
        if (!s.check(api.xrEnumerateSwapchainImages(
                         eye.swapchain, n, &n,
                         reinterpret_cast<XrSwapchainImageBaseHeader*>(images.data())),
                     "xrEnumerateSwapchainImages")) {
            return nullptr;
        }
        for (const XrSwapchainImageVulkan2KHR& im : images) {
            VkImageViewCreateInfo vi{};
            vi.sType = VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO;
            vi.image = im.image;
            vi.viewType = VK_IMAGE_VIEW_TYPE_2D;
            vi.format = s.format;
            vi.subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};
            VkImageView view = VK_NULL_HANDLE;
            if (vkCreateImageView(s.device, &vi, nullptr, &view) != VK_SUCCESS) {
                VIPER_LOG_ERROR("xr", "cannot create a view of an eye image");
                return nullptr;
            }
            eye.images.push_back(im.image);
            eye.views.push_back(view);
        }
    }
    VIPER_LOG_INFO("xr", "session created: 2 eye swapchains of {} images, {}x{}, format {}",
                   s.eyes[0].images.size(), s.extent.width, s.extent.height,
                   static_cast<int>(s.format));
    s.read_hidden_mesh();
    return out;
}

void Session::poll() {
    Impl& s = *impl_;
    const Api& api = s.api();
    auto ev = make<XrEventDataBuffer>(XR_TYPE_EVENT_DATA_BUFFER);
    while (api.xrPollEvent(s.rt->instance, &ev) == XR_SUCCESS) {
        switch (ev.type) {
            case XR_TYPE_EVENT_DATA_SESSION_STATE_CHANGED: {
                const auto& e = *reinterpret_cast<const XrEventDataSessionStateChanged*>(&ev);
                s.state = e.state;
                VIPER_LOG_INFO("xr", "session {}", state_name(e.state));
                if (e.state == XR_SESSION_STATE_READY && !s.running) {
                    auto bi = make<XrSessionBeginInfo>(XR_TYPE_SESSION_BEGIN_INFO);
                    bi.primaryViewConfigurationType = kViewConfig;
                    s.running = s.check(api.xrBeginSession(s.session, &bi), "xrBeginSession");
                    s.read_hidden_mesh();  // some runtimes may know it only now
                } else if (e.state == XR_SESSION_STATE_STOPPING && s.running) {
                    s.check(api.xrEndSession(s.session), "xrEndSession");
                    s.running = false;
                } else if (e.state == XR_SESSION_STATE_EXITING ||
                           e.state == XR_SESSION_STATE_LOSS_PENDING) {
                    s.exit = true;
                }
                break;
            }
            case XR_TYPE_EVENT_DATA_VISIBILITY_MASK_CHANGED_KHR: s.read_hidden_mesh(); break;
            case XR_TYPE_EVENT_DATA_INSTANCE_LOSS_PENDING:
                VIPER_LOG_WARN("xr", "the OpenXR runtime is going away");
                s.exit = true;
                break;
            case XR_TYPE_EVENT_DATA_EVENTS_LOST:
                VIPER_LOG_WARN("xr", "OpenXR events were lost");
                break;
            default: break;
        }
        ev = make<XrEventDataBuffer>(XR_TYPE_EVENT_DATA_BUFFER);
    }
}

bool Session::running() const noexcept {
    return impl_->running;
}

bool Session::focused() const noexcept {
    return impl_->state == XR_SESSION_STATE_FOCUSED;
}

bool Session::exit_requested() const noexcept {
    return impl_->exit;
}

const HiddenMesh& Session::hidden_mesh() const noexcept {
    return impl_->hidden;
}

VkExtent2D Session::eye_extent() const noexcept {
    return impl_->extent;
}

VkFormat Session::format() const noexcept {
    return impl_->format;
}

Frame Session::wait_frame() {
    Impl& s = *impl_;
    const Api& api = s.api();
    Frame f;
    auto fs = make<XrFrameState>(XR_TYPE_FRAME_STATE);
    if (!s.check(api.xrWaitFrame(s.session, nullptr, &fs), "xrWaitFrame")) {
        return f;
    }
    f.display_time = fs.predictedDisplayTime;
    f.period_ns = fs.predictedDisplayPeriod;
    f.display_monotonic_ns = s.rt->monotonic_ns(fs.predictedDisplayTime);
    if (f.display_monotonic_ns == 0) {
        f.display_monotonic_ns = platform::monotonic_ns() +
                                 static_cast<std::uint64_t>(std::max<XrDuration>(f.period_ns, 0));
    }
    if (!s.check(api.xrBeginFrame(s.session, nullptr), "xrBeginFrame")) {
        return f;
    }
    f.began = true;
    f.should_render = fs.shouldRender == XR_TRUE;
    if (!f.should_render) {
        return f;
    }
    auto li = make<XrViewLocateInfo>(XR_TYPE_VIEW_LOCATE_INFO);
    li.viewConfigurationType = kViewConfig;
    li.displayTime = fs.predictedDisplayTime;
    li.space = s.space;
    auto vs = make<XrViewState>(XR_TYPE_VIEW_STATE);
    std::array<XrView, 2> views{};
    views.fill(make<XrView>(XR_TYPE_VIEW));
    std::uint32_t n = 0;
    if (!s.check(api.xrLocateViews(s.session, &li, &vs, 2, &n, views.data()), "xrLocateViews") ||
        n != 2) {
        return f;
    }
    f.poses_valid = (vs.viewStateFlags & XR_VIEW_STATE_ORIENTATION_VALID_BIT) != 0 &&
                    (vs.viewStateFlags & XR_VIEW_STATE_POSITION_VALID_BIT) != 0;
    for (std::size_t i = 0; i < 2; ++i) {
        f.eyes[i].pose = to_pose(views[i].pose);
        const XrFovf& v = views[i].fov;
        const auto t = [](float a) { return std::tan(static_cast<double>(a)); };
        f.eyes[i].fov = {t(-v.angleLeft), t(v.angleRight), t(v.angleUp), t(-v.angleDown)};
    }
    f.drawn = f.eyes;
    return f;
}

std::vector<EyeImage> Session::acquire() {
    Impl& s = *impl_;
    const Api& api = s.api();
    std::vector<EyeImage> out;
    for (Impl::Eye& e : s.eyes) {
        std::uint32_t index = 0;
        if (!s.check(api.xrAcquireSwapchainImage(e.swapchain, nullptr, &index),
                     "xrAcquireSwapchainImage")) {
            break;
        }
        auto wi = make<XrSwapchainImageWaitInfo>(XR_TYPE_SWAPCHAIN_IMAGE_WAIT_INFO);
        // Indefinite: a timeout returns XR_TIMEOUT_EXPIRED (+1), which passes
        // the XR_FAILED (< 0) check and would draw into an image the runtime
        // may still be showing. Only mark the eye acquired once the wait
        // succeeds; on failure release the image we just took and stop.
        wi.timeout = XR_INFINITE_DURATION;
        if (!s.check(api.xrWaitSwapchainImage(e.swapchain, &wi), "xrWaitSwapchainImage")) {
            api.xrReleaseSwapchainImage(e.swapchain, nullptr);
            break;
        }
        e.acquired = index;
        out.push_back({e.images[index], e.views[index], s.format, s.extent});
    }
    if (out.size() != 2) {
        // Release what was acquired now; end_frame() then submits no layer.
        for (Impl::Eye& e : s.eyes) {
            if (e.acquired != UINT32_MAX) {
                api.xrReleaseSwapchainImage(e.swapchain, nullptr);
                e.acquired = UINT32_MAX;
            }
        }
        out.clear();
    }
    return out;
}

void Session::end_frame(const Frame& frame) {
    Impl& s = *impl_;
    const Api& api = s.api();
    if (!frame.began) {
        return;
    }
    bool drawn = true;
    for (Impl::Eye& e : s.eyes) {
        if (e.acquired == UINT32_MAX) {
            drawn = false;
            continue;
        }
        s.check(api.xrReleaseSwapchainImage(e.swapchain, nullptr), "xrReleaseSwapchainImage");
        e.acquired = UINT32_MAX;
    }
    std::array<XrCompositionLayerProjectionView, 2> pv{};
    auto layer = make<XrCompositionLayerProjection>(XR_TYPE_COMPOSITION_LAYER_PROJECTION);
    const XrCompositionLayerBaseHeader* layers[] = {
        reinterpret_cast<const XrCompositionLayerBaseHeader*>(&layer)};
    auto ei = make<XrFrameEndInfo>(XR_TYPE_FRAME_END_INFO);
    ei.displayTime = frame.display_time;
    ei.environmentBlendMode = XR_ENVIRONMENT_BLEND_MODE_OPAQUE;
    if (drawn && frame.should_render) {
        for (std::size_t i = 0; i < 2; ++i) {
            pv[i] =
                make<XrCompositionLayerProjectionView>(XR_TYPE_COMPOSITION_LAYER_PROJECTION_VIEW);
            pv[i].pose = to_xr(frame.drawn[i].pose);
            pv[i].fov = to_xr(frame.drawn[i].fov);
            pv[i].subImage.swapchain = s.eyes[i].swapchain;
            pv[i].subImage.imageRect = {{0, 0},
                                        {static_cast<std::int32_t>(s.extent.width),
                                         static_cast<std::int32_t>(s.extent.height)}};
            pv[i].subImage.imageArrayIndex = 0;
        }
        layer.space = s.space;
        layer.viewCount = 2;
        layer.views = pv.data();
        ei.layerCount = 1;
        ei.layers = layers;
    }
    s.check(api.xrEndFrame(s.session, &ei), "xrEndFrame");
}

}  // namespace viper::xr
