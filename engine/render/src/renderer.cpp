#include <viper/core/log.hpp>
#include <viper/core/profile.hpp>
#include <viper/render/renderer.hpp>

#include <SDL3/SDL_events.h>
#include <imgui.h>
#include <imgui_impl_sdl3.h>
#include <imgui_impl_vulkan.h>

namespace viper::render {

namespace {

void check_vk(VkResult r) {
    if (r != VK_SUCCESS) {
        VIPER_LOG_ERROR("render", "ImGui Vulkan backend: {}", platform::vk_result_name(r));
    }
}

void image_barrier(VkCommandBuffer cmd, VkImage image, VkImageLayout from, VkImageLayout to,
                   VkPipelineStageFlags2 src_stage, VkAccessFlags2 src_access,
                   VkPipelineStageFlags2 dst_stage, VkAccessFlags2 dst_access) {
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
    b.subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};
    VkDependencyInfo dep{};
    dep.sType = VK_STRUCTURE_TYPE_DEPENDENCY_INFO;
    dep.imageMemoryBarrierCount = 1;
    dep.pImageMemoryBarriers = &b;
    vkCmdPipelineBarrier2(cmd, &dep);
}

}  // namespace

Renderer::Renderer(platform::Window& window, platform::VulkanDevice& device)
    : window_(window), dev_(device), swapchain_(device) {
    std::uint32_t w = 0;
    std::uint32_t h = 0;
    window_.pixel_size(w, h);
    if (!swapchain_.create(w == 0 ? 1 : w, h == 0 ? 1 : h)) {
        return;
    }
    const VkDevice d = dev_.device();
    for (Frame& f : frames_) {
        VkCommandPoolCreateInfo pci{};
        pci.sType = VK_STRUCTURE_TYPE_COMMAND_POOL_CREATE_INFO;
        pci.flags = VK_COMMAND_POOL_CREATE_TRANSIENT_BIT;
        pci.queueFamilyIndex = dev_.queue_family();
        VkCommandBufferAllocateInfo cai{};
        cai.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO;
        cai.level = VK_COMMAND_BUFFER_LEVEL_PRIMARY;
        cai.commandBufferCount = 1;
        VkFenceCreateInfo fci{};
        fci.sType = VK_STRUCTURE_TYPE_FENCE_CREATE_INFO;
        fci.flags = VK_FENCE_CREATE_SIGNALED_BIT;
        VkSemaphoreCreateInfo sci{};
        sci.sType = VK_STRUCTURE_TYPE_SEMAPHORE_CREATE_INFO;
        if (vkCreateCommandPool(d, &pci, nullptr, &f.pool) != VK_SUCCESS) {
            VIPER_LOG_ERROR("render", "cannot create a command pool");
            return;
        }
        cai.commandPool = f.pool;
        if (vkAllocateCommandBuffers(d, &cai, &f.cmd) != VK_SUCCESS ||
            vkCreateFence(d, &fci, nullptr, &f.in_flight) != VK_SUCCESS ||
            vkCreateSemaphore(d, &sci, nullptr, &f.image_acquired) != VK_SUCCESS) {
            VIPER_LOG_ERROR("render", "cannot create per-frame objects");
            return;
        }
    }

    IMGUI_CHECKVERSION();
    ImGui::CreateContext();
    ImGuiIO& io = ImGui::GetIO();
    io.IniFilename = nullptr;  // no imgui.ini next to the binary; layout is code
    io.ConfigFlags |= ImGuiConfigFlags_NavEnableKeyboard;
    ImGui::StyleColorsDark();
    if (!ImGui_ImplSDL3_InitForVulkan(window_.sdl())) {
        VIPER_LOG_ERROR("render", "ImGui SDL3 backend failed to initialise");
        return;
    }
    color_format_ = swapchain_.format();
    ImGui_ImplVulkan_InitInfo info{};
    info.ApiVersion = VK_API_VERSION_1_3;
    info.Instance = dev_.instance();
    info.PhysicalDevice = dev_.physical();
    info.Device = d;
    info.QueueFamily = dev_.queue_family();
    info.Queue = dev_.queue();
    info.DescriptorPoolSize = 16;
    info.MinImageCount = swapchain_.min_image_count();
    info.ImageCount = swapchain_.image_count();
    info.UseDynamicRendering = true;
    info.PipelineInfoMain.MSAASamples = VK_SAMPLE_COUNT_1_BIT;
    info.PipelineInfoMain.PipelineRenderingCreateInfo.sType =
        VK_STRUCTURE_TYPE_PIPELINE_RENDERING_CREATE_INFO;
    info.PipelineInfoMain.PipelineRenderingCreateInfo.colorAttachmentCount = 1;
    info.PipelineInfoMain.PipelineRenderingCreateInfo.pColorAttachmentFormats = &color_format_;
    info.CheckVkResultFn = check_vk;
    if (!ImGui_ImplVulkan_Init(&info)) {
        ImGui_ImplSDL3_Shutdown();
        VIPER_LOG_ERROR("render", "ImGui Vulkan backend failed to initialise");
        return;
    }
    imgui_ready_ = true;
    ok_ = true;
    VIPER_LOG_INFO("render", "renderer ready: {} frames in flight, dynamic rendering, ImGui {}",
                   kFramesInFlight, ImGui::GetVersion());
}

Renderer::~Renderer() {
    if (dev_.device() == VK_NULL_HANDLE) {
        return;
    }
    vkDeviceWaitIdle(dev_.device());
    if (imgui_ready_) {
        ImGui_ImplVulkan_Shutdown();
        ImGui_ImplSDL3_Shutdown();
    }
    if (ImGui::GetCurrentContext() != nullptr) {
        ImGui::DestroyContext();
    }
    for (Frame& f : frames_) {
        if (f.image_acquired != VK_NULL_HANDLE) {
            vkDestroySemaphore(dev_.device(), f.image_acquired, nullptr);
        }
        if (f.in_flight != VK_NULL_HANDLE) {
            vkDestroyFence(dev_.device(), f.in_flight, nullptr);
        }
        if (f.pool != VK_NULL_HANDLE) {
            vkDestroyCommandPool(dev_.device(), f.pool, nullptr);
        }
    }
    swapchain_.destroy();
}

bool Renderer::handle_event(const SDL_Event& event) {
    if (!imgui_ready_) {
        return false;
    }
    ImGui_ImplSDL3_ProcessEvent(&event);
    const ImGuiIO& io = ImGui::GetIO();
    const bool keyboard = event.type == SDL_EVENT_KEY_DOWN || event.type == SDL_EVENT_KEY_UP ||
                          event.type == SDL_EVENT_TEXT_INPUT;
    return keyboard ? io.WantCaptureKeyboard : io.WantCaptureMouse;
}

bool Renderer::rebuild_swapchain() {
    std::uint32_t w = 0;
    std::uint32_t h = 0;
    window_.pixel_size(w, h);
    if (w == 0 || h == 0) {
        return false;  // minimised: try again next frame
    }
    const VkFormat before = swapchain_.format();
    if (!swapchain_.create(w, h)) {
        return false;
    }
    if (swapchain_.format() != before) {
        VIPER_LOG_WARN("render", "swapchain format changed on rebuild; UI pipeline may mismatch");
    }
    ImGui_ImplVulkan_SetMinImageCount(swapchain_.min_image_count());
    resize_pending_ = false;
    ++rebuilds_;
    VIPER_LOG_DEBUG("render", "swapchain rebuilt: {}x{}", w, h);
    return true;
}

bool Renderer::begin_frame() {
    VIPER_PROFILE_ZONE("render.begin_frame");
    if (!ok_) {
        return false;
    }
    if (resize_pending_ || swapchain_.handle() == VK_NULL_HANDLE) {
        if (!rebuild_swapchain()) {
            return false;
        }
    }
    Frame& f = frames_[frame_index_];
    const VkDevice d = dev_.device();
    vkWaitForFences(d, 1, &f.in_flight, VK_TRUE, UINT64_MAX);

    const VkResult acquired = vkAcquireNextImageKHR(
        d, swapchain_.handle(), UINT64_MAX, f.image_acquired, VK_NULL_HANDLE, &image_index_);
    if (acquired == VK_ERROR_OUT_OF_DATE_KHR) {
        resize_pending_ = true;
        return false;
    }
    if (acquired == VK_SUBOPTIMAL_KHR) {
        resize_pending_ = true;  // draw this one, rebuild after present
    } else if (acquired != VK_SUCCESS) {
        VIPER_LOG_ERROR("render", "vkAcquireNextImageKHR: {}", platform::vk_result_name(acquired));
        return false;
    }
    vkResetFences(d, 1, &f.in_flight);

    ImGui_ImplVulkan_NewFrame();
    ImGui_ImplSDL3_NewFrame();
    ImGui::NewFrame();
    frame_started_ = true;
    return true;
}

void Renderer::end_frame(const std::array<float, 4>& clear_rgba) {
    VIPER_PROFILE_ZONE("render.end_frame");
    if (!frame_started_) {
        return;
    }
    frame_started_ = false;
    ImGui::Render();
    ImDrawData* draw = ImGui::GetDrawData();

    Frame& f = frames_[frame_index_];
    vkResetCommandPool(dev_.device(), f.pool, 0);
    VkCommandBufferBeginInfo bi{};
    bi.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO;
    bi.flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT;
    vkBeginCommandBuffer(f.cmd, &bi);

    const VkImage image = swapchain_.image(image_index_);
    image_barrier(f.cmd, image, VK_IMAGE_LAYOUT_UNDEFINED, VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL,
                  VK_PIPELINE_STAGE_2_COLOR_ATTACHMENT_OUTPUT_BIT, VK_ACCESS_2_NONE,
                  VK_PIPELINE_STAGE_2_COLOR_ATTACHMENT_OUTPUT_BIT,
                  VK_ACCESS_2_COLOR_ATTACHMENT_WRITE_BIT | VK_ACCESS_2_COLOR_ATTACHMENT_READ_BIT);

    VkRenderingAttachmentInfo color{};
    color.sType = VK_STRUCTURE_TYPE_RENDERING_ATTACHMENT_INFO;
    color.imageView = swapchain_.view(image_index_);
    color.imageLayout = VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL;
    color.loadOp = VK_ATTACHMENT_LOAD_OP_CLEAR;
    color.storeOp = VK_ATTACHMENT_STORE_OP_STORE;
    color.clearValue.color = {{clear_rgba[0], clear_rgba[1], clear_rgba[2], clear_rgba[3]}};
    VkRenderingInfo ri{};
    ri.sType = VK_STRUCTURE_TYPE_RENDERING_INFO;
    ri.renderArea = {{0, 0}, swapchain_.extent()};
    ri.layerCount = 1;
    ri.colorAttachmentCount = 1;
    ri.pColorAttachments = &color;
    vkCmdBeginRendering(f.cmd, &ri);
    ImGui_ImplVulkan_RenderDrawData(draw, f.cmd);
    vkCmdEndRendering(f.cmd);

    image_barrier(f.cmd, image, VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL,
                  VK_IMAGE_LAYOUT_PRESENT_SRC_KHR, VK_PIPELINE_STAGE_2_COLOR_ATTACHMENT_OUTPUT_BIT,
                  VK_ACCESS_2_COLOR_ATTACHMENT_WRITE_BIT, VK_PIPELINE_STAGE_2_NONE,
                  VK_ACCESS_2_NONE);
    vkEndCommandBuffer(f.cmd);

    VkSemaphoreSubmitInfo wait{};
    wait.sType = VK_STRUCTURE_TYPE_SEMAPHORE_SUBMIT_INFO;
    wait.semaphore = f.image_acquired;
    wait.stageMask = VK_PIPELINE_STAGE_2_COLOR_ATTACHMENT_OUTPUT_BIT;
    VkSemaphoreSubmitInfo signal{};
    signal.sType = VK_STRUCTURE_TYPE_SEMAPHORE_SUBMIT_INFO;
    signal.semaphore = swapchain_.render_done(image_index_);
    signal.stageMask = VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT;
    VkCommandBufferSubmitInfo cbi{};
    cbi.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_SUBMIT_INFO;
    cbi.commandBuffer = f.cmd;
    VkSubmitInfo2 si{};
    si.sType = VK_STRUCTURE_TYPE_SUBMIT_INFO_2;
    si.waitSemaphoreInfoCount = 1;
    si.pWaitSemaphoreInfos = &wait;
    si.commandBufferInfoCount = 1;
    si.pCommandBufferInfos = &cbi;
    si.signalSemaphoreInfoCount = 1;
    si.pSignalSemaphoreInfos = &signal;
    const VkResult submitted = vkQueueSubmit2(dev_.queue(), 1, &si, f.in_flight);
    if (submitted != VK_SUCCESS) {
        VIPER_LOG_ERROR("render", "vkQueueSubmit2: {}", platform::vk_result_name(submitted));
    }

    const VkSemaphore render_done = swapchain_.render_done(image_index_);
    const VkSwapchainKHR sc = swapchain_.handle();
    VkPresentInfoKHR pi{};
    pi.sType = VK_STRUCTURE_TYPE_PRESENT_INFO_KHR;
    pi.waitSemaphoreCount = 1;
    pi.pWaitSemaphores = &render_done;
    pi.swapchainCount = 1;
    pi.pSwapchains = &sc;
    pi.pImageIndices = &image_index_;
    const VkResult presented = vkQueuePresentKHR(dev_.queue(), &pi);
    if (presented == VK_ERROR_OUT_OF_DATE_KHR || presented == VK_SUBOPTIMAL_KHR) {
        resize_pending_ = true;
    } else if (presented != VK_SUCCESS) {
        VIPER_LOG_ERROR("render", "vkQueuePresentKHR: {}", platform::vk_result_name(presented));
    }
    frame_index_ = (frame_index_ + 1) % kFramesInFlight;
}

}  // namespace viper::render
