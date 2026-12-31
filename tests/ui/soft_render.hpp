// RmlUi's render interface in software, to look at a screen without a GPU. It
// draws what the game's rml_pass draws: geometry, images, scissoring and
// transforms, one sample per pixel, blended in linear light. What rml_pass
// lacks it leaves out as well, and names it in unsupported().
#pragma once

#include <RmlUi/Core/RenderInterface.h>
#include <array>
#include <cstddef>
#include <cstdint>
#include <map>
#include <set>
#include <string>
#include <vector>

namespace viper::tests {

class SoftRender final : public Rml::RenderInterface {
public:
    SoftRender(int width, int height);

    // Start a picture of one colour.
    void begin(Rml::Colourb background);
    // The picture so far: 8-bit sRGB, red, green and blue, rows from the top.
    [[nodiscard]] std::vector<std::uint8_t> picture() const;
    // What was asked for since begin() and rml_pass cannot draw.
    [[nodiscard]] const std::set<std::string>& unsupported() const noexcept { return unsupported_; }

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
    void EnableClipMask(bool enable) override;
    Rml::LayerHandle PushLayer() override;
    Rml::CompiledFilterHandle CompileFilter(const Rml::String& name,
                                            const Rml::Dictionary& parameters) override;
    Rml::CompiledShaderHandle CompileShader(const Rml::String& name,
                                            const Rml::Dictionary& parameters) override;

private:
    using Rgba = std::array<float, 4>;  // premultiplied, sRGB-encoded, 0..1
    struct Geometry {
        std::vector<Rml::Vertex> vertices;
        std::vector<int> indices;
    };
    struct Texture {
        int width = 0, height = 0;
        std::vector<std::uint8_t> rgba;  // premultiplied, sRGB-encoded

        [[nodiscard]] Rgba sample(Rml::Vector2f uv) const;
    };
    struct Corner {
        Rml::Vector2f at;  // pixels
        Rgba colour{};
        Rml::Vector2f uv;
    };

    [[nodiscard]] Rml::Vector2f place(Rml::Vector2f position) const;
    void draw(std::array<Corner, 3> corners, const Texture* texture);
    void blend(int x, int y, const Rgba& colour);

    int width_;
    int height_;
    std::vector<float> light_;  // linear, red, green and blue
    std::map<Rml::CompiledGeometryHandle, Geometry> geometries_;
    std::map<Rml::TextureHandle, Texture> textures_;
    std::uintptr_t last_handle_ = 0;
    bool scissor_on_ = false;
    Rml::Rectanglei scissor_;
    bool transformed_ = false;
    Rml::Matrix4f transform_;
    std::set<std::string> unsupported_;
};

}  // namespace viper::tests
