// The product UI's renderer (Plan F): RmlUi's render interface on Viper's
// GPU helpers and render graph.
//
// RmlUi lays out documents (menus, settings) and calls this interface: it
// compiles geometry once (a vertex and index buffer each, kept until RmlUi
// releases it), takes textures (the font atlas, images), and while the
// app's Rml::Context::Render() runs, asks for draws with a translation, a
// texture, a scissor rectangle and a transform. Those draws are recorded
// here as a list and drawn by one "ui" pass onto an output image (the
// window, later a VR quad layer's image), after the HUD and before the
// screenshot copy, so screenshots show the menus but not the debug UI.
//
// Nothing waits for the GPU: a texture's pixels lie in a staging buffer until
// the next "ui" pass copies them, before it draws.
//
// RmlUi's own Vulkan backend is not used: it creates its own instance,
// device and swapchain. This one shares the renderer's device, memory
// allocator, pipeline cache and deferred destruction.
//
// Not implemented yet (RmlUi then skips the effect): clip masks (rounded
// overflow clipping, clipping under transforms), layers and filters (blur,
// drop shadow, opacity groups) and shaders (gradients). Plain boxes, borders,
// rounded corners, images, text, transforms and scissoring work.
#pragma once

#include "context.hpp"

#include <viper/render/gpu.hpp>
#include <viper/render/graph.hpp>

#include <RmlUi/Core/RenderInterface.h>
#include <array>
#include <cstdint>
#include <utility>
#include <vector>

namespace viper::render {

class RmlPass final : public Rml::RenderInterface {
public:
    explicit RmlPass(RenderContext& ctx);
    RmlPass(const RmlPass&) = delete;
    RmlPass& operator=(const RmlPass&) = delete;
    RmlPass(RmlPass&&) = delete;
    RmlPass& operator=(RmlPass&&) = delete;
    ~RmlPass() override;

    [[nodiscard]] bool ok() const noexcept { return ok_; }

    // Draw what RmlUi rendered since the last call onto `output` (nothing
    // if it rendered nothing), then start a new list.
    void add_pass(RenderGraph& graph, Image& output, VkExtent2D extent);
    // Forget the draws recorded this frame (no image to draw them on). New
    // textures go up with the next frame that is drawn.
    void skip() { draws_.clear(); }

    // --- Rml::RenderInterface ---
    Rml::CompiledGeometryHandle CompileGeometry(Rml::Span<const Rml::Vertex> vertices,
                                                Rml::Span<const int> indices) override;
    void RenderGeometry(Rml::CompiledGeometryHandle geometry, Rml::Vector2f translation,
                        Rml::TextureHandle texture) override;
    void ReleaseGeometry(Rml::CompiledGeometryHandle geometry) override;
    Rml::TextureHandle LoadTexture(Rml::Vector2i& dimensions, const Rml::String& source) override;
    Rml::TextureHandle GenerateTexture(Rml::Span<const Rml::byte> source,
                                       Rml::Vector2i dimensions) override;
    void ReleaseTexture(Rml::TextureHandle texture) override;
    void EnableScissorRegion(bool enable) override;
    void SetScissorRegion(Rml::Rectanglei region) override;
    void SetTransform(const Rml::Matrix4f* transform) override;

private:
    struct Geometry {
        Buffer buffer;  // vertices, then indices from index_offset
        VkDeviceSize index_offset = 0;
        std::uint32_t index_count = 0;
    };
    struct Texture {
        Image image;
        VkDescriptorSet set = VK_NULL_HANDLE;
        Buffer staging;  // the pixels, until they are uploaded
    };
    struct Draw {
        VkBuffer buffer = VK_NULL_HANDLE;
        VkDeviceSize index_offset = 0;
        std::uint32_t index_count = 0;
        VkDescriptorSet set = VK_NULL_HANDLE;
        std::array<float, 2> translation{};
        bool scissor = false;
        VkRect2D scissor_rect{};
        std::uint32_t transform = 0;  // index into transforms_ (0: identity)
    };

    // A texture from RGBA8 premultiplied pixels; null on failure (logged).
    Texture* create_texture(const std::uint8_t* rgba, std::uint32_t width, std::uint32_t height,
                            const char* name);
    void upload(VkCommandBuffer cmd, Texture& texture);
    [[nodiscard]] VkPipeline pipeline_for(VkFormat format);

    RenderContext& ctx_;
    bool ok_ = false;
    VkDescriptorSetLayout set_layout_ = VK_NULL_HANDLE;
    VkPipelineLayout layout_ = VK_NULL_HANDLE;
    VkDescriptorPool pool_ = VK_NULL_HANDLE;
    std::vector<std::pair<VkFormat, VkPipeline>> pipes_;  // by output format
    Texture* white_ = nullptr;                            // for untextured geometry
    std::vector<Texture*> not_uploaded_;

    // This frame's draws and the transforms they use ([0] is the identity).
    std::vector<Draw> draws_;
    std::vector<std::array<float, 16>> transforms_;
    std::uint32_t current_transform_ = 0;
    bool scissor_ = false;
    VkRect2D scissor_rect_{};
};

}  // namespace viper::render
