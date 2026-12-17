#include "ui_layer.hpp"

#include <viper/core/log.hpp>

#include <SDL3/SDL_events.h>
#include <bit>
#include <imgui.h>
#include <imgui_impl_sdl3.h>
#include <imgui_impl_vulkan.h>
#include <vector>

namespace viper::render {

namespace {

void check_vk(VkResult r) {
    if (r != VK_SUCCESS) {
        VIPER_LOG_ERROR("render", "ImGui Vulkan backend: {}", platform::vk_result_name(r));
    }
}

}  // namespace

UiLayer::UiLayer(platform::Window& window, platform::VulkanDevice& device,
                 const platform::Swapchain& swapchain) {
    IMGUI_CHECKVERSION();
    ImGui::CreateContext();
    ImGuiIO& io = ImGui::GetIO();
    io.IniFilename = nullptr;  // no imgui.ini next to the binary; layout is code
    io.ConfigFlags |= ImGuiConfigFlags_NavEnableKeyboard;
    ImGui::StyleColorsDark();
    if (!ImGui_ImplSDL3_InitForVulkan(window.sdl())) {
        VIPER_LOG_ERROR("render", "ImGui SDL3 backend failed to initialise");
        return;
    }
    sdl_ready_ = true;
    color_format_ = swapchain.format();
    ImGui_ImplVulkan_InitInfo info{};
    info.ApiVersion = VK_API_VERSION_1_3;
    info.Instance = device.instance();
    info.PhysicalDevice = device.physical();
    info.Device = device.device();
    info.QueueFamily = device.queue_family();
    info.Queue = device.queue();
    info.DescriptorPoolSize = 16;
    info.MinImageCount = swapchain.min_image_count();
    info.ImageCount = swapchain.image_count();
    info.UseDynamicRendering = true;
    info.PipelineInfoMain.MSAASamples = VK_SAMPLE_COUNT_1_BIT;
    info.PipelineInfoMain.PipelineRenderingCreateInfo.sType =
        VK_STRUCTURE_TYPE_PIPELINE_RENDERING_CREATE_INFO;
    info.PipelineInfoMain.PipelineRenderingCreateInfo.colorAttachmentCount = 1;
    info.PipelineInfoMain.PipelineRenderingCreateInfo.pColorAttachmentFormats = &color_format_;
    info.CheckVkResultFn = check_vk;
    if (!ImGui_ImplVulkan_Init(&info)) {
        VIPER_LOG_ERROR("render", "ImGui Vulkan backend failed to initialise");
        return;
    }
    ok_ = true;
}

UiLayer::~UiLayer() {
    if (ok_) {
        ImGui_ImplVulkan_Shutdown();
    }
    if (sdl_ready_) {
        ImGui_ImplSDL3_Shutdown();
    }
    if (ImGui::GetCurrentContext() != nullptr) {
        ImGui::DestroyContext();
    }
}

bool UiLayer::handle_event(const SDL_Event& event) {
    if (!ok_) {
        return false;
    }
    ImGui_ImplSDL3_ProcessEvent(&event);
    const ImGuiIO& io = ImGui::GetIO();
    const bool keyboard = event.type == SDL_EVENT_KEY_DOWN || event.type == SDL_EVENT_KEY_UP ||
                          event.type == SDL_EVENT_TEXT_INPUT;
    return keyboard ? io.WantCaptureKeyboard : io.WantCaptureMouse;
}

void UiLayer::swapchain_rebuilt(const platform::Swapchain& swapchain) {
    if (swapchain.format() != color_format_) {
        VIPER_LOG_WARN("render", "swapchain format changed on rebuild; UI pipeline may mismatch");
    }
    ImGui_ImplVulkan_SetMinImageCount(swapchain.min_image_count());
}

void UiLayer::new_frame() {
    ImGui_ImplVulkan_NewFrame();
    ImGui_ImplSDL3_NewFrame();
    ImGui::NewFrame();
}

void UiLayer::skip() {
    ImGui::EndFrame();
}

std::uint64_t UiLayer::add_texture(VkImageView view) {
    if (!ok_ || view == VK_NULL_HANDLE) {
        return 0;
    }
    const VkDescriptorSet set =
        ImGui_ImplVulkan_AddTexture(view, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL);
    return std::bit_cast<std::uint64_t>(set);
}

void UiLayer::remove_texture_later(Gpu& gpu, std::uint64_t texture) {
    if (texture == 0) {
        return;
    }
    gpu.defer([texture] {
        // Only while the Vulkan backend is up (its pool holds the set).
        if (ImGui::GetCurrentContext() != nullptr &&
            ImGui::GetIO().BackendRendererUserData != nullptr) {
            ImGui_ImplVulkan_RemoveTexture(std::bit_cast<VkDescriptorSet>(texture));
        }
    });
}

void UiLayer::add_pass(RenderGraph& graph, Image& output, VkExtent2D extent,
                       std::span<Image* const> shown) {
    ImGui::Render();
    ImDrawData* draw = ImGui::GetDrawData();
    std::vector<ImageUse> uses{{&output, Use::ColorWrite}};
    for (Image* img : shown) {
        uses.push_back({img, Use::SampledGraphics});
    }
    graph.add_pass("debug ui", std::move(uses), [&output, extent, draw](PassContext& c) {
        VkRenderingAttachmentInfo color{};
        color.sType = VK_STRUCTURE_TYPE_RENDERING_ATTACHMENT_INFO;
        color.imageView = output.view;
        color.imageLayout = VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL;
        color.loadOp = VK_ATTACHMENT_LOAD_OP_LOAD;
        color.storeOp = VK_ATTACHMENT_STORE_OP_STORE;
        VkRenderingInfo ri{};
        ri.sType = VK_STRUCTURE_TYPE_RENDERING_INFO;
        ri.renderArea = {{0, 0}, extent};
        ri.layerCount = 1;
        ri.colorAttachmentCount = 1;
        ri.pColorAttachments = &color;
        vkCmdBeginRendering(c.cmd, &ri);
        ImGui_ImplVulkan_RenderDrawData(draw, c.cmd);
        vkCmdEndRendering(c.cmd);
    });
}

}  // namespace viper::render
