#include "soft_render.hpp"

#include <algorithm>
#include <cmath>
#include <memory>
#include <utility>

#define STB_IMAGE_IMPLEMENTATION
#define STBI_ONLY_PNG
#include <stb_image.h>

namespace viper::tests {

namespace {

float to_linear(float c) {
    return c <= 0.04045F ? c / 12.92F : std::pow((c + 0.055F) / 1.055F, 2.4F);
}

float to_srgb(float c) {
    return c <= 0.0031308F ? c * 12.92F : 1.055F * std::pow(c, 1.0F / 2.4F) - 0.055F;
}

std::size_t index(int i) {
    return static_cast<std::size_t>(i);
}

// Twice the area of the triangle a, b, p: positive on the inner side of the
// edge from a to b, for corners in clockwise order.
float edge(Rml::Vector2f a, Rml::Vector2f b, Rml::Vector2f p) {
    return (b.x - a.x) * (p.y - a.y) - (b.y - a.y) * (p.x - a.x);
}

// A pixel centre on an edge that two triangles share belongs to the one whose
// top or left edge it is, as on the GPU, so that it is drawn once.
bool covers(float side, Rml::Vector2f a, Rml::Vector2f b) {
    const bool top_or_left = (a.y == b.y && b.x > a.x) || b.y < a.y;
    return side > 0.0F || (side == 0.0F && top_or_left);
}

struct StbFree {
    void operator()(stbi_uc* pixels) const noexcept { stbi_image_free(pixels); }
};

}  // namespace

SoftRender::SoftRender(int width, int height)
    : width_(width), height_(height), light_(index(width) * index(height) * 3) {}

void SoftRender::begin(Rml::Colourb background) {
    const std::array<float, 3> rgb{to_linear(static_cast<float>(background.red) / 255.0F),
                                   to_linear(static_cast<float>(background.green) / 255.0F),
                                   to_linear(static_cast<float>(background.blue) / 255.0F)};
    for (std::size_t i = 0; i < light_.size(); ++i) {
        light_[i] = rgb[i % 3];
    }
    unsupported_.clear();
}

std::vector<std::uint8_t> SoftRender::picture() const {
    std::vector<std::uint8_t> out(light_.size());
    std::transform(light_.begin(), light_.end(), out.begin(), [](float c) {
        return static_cast<std::uint8_t>(std::lround(std::clamp(to_srgb(c), 0.0F, 1.0F) * 255.0F));
    });
    return out;
}

Rml::CompiledGeometryHandle SoftRender::CompileGeometry(Rml::Span<const Rml::Vertex> vertices,
                                                        Rml::Span<const int> indices) {
    geometries_[++last_handle_] = {{vertices.begin(), vertices.end()},
                                   {indices.begin(), indices.end()}};
    return last_handle_;
}

void SoftRender::ReleaseGeometry(Rml::CompiledGeometryHandle geometry) {
    geometries_.erase(geometry);
}

Rml::TextureHandle SoftRender::LoadTexture(Rml::Vector2i& dimensions, const Rml::String& source) {
    int channels = 0;
    const std::unique_ptr<stbi_uc, StbFree> pixels{
        stbi_load(source.c_str(), &dimensions.x, &dimensions.y, &channels, 4)};
    if (!pixels) {
        return 0;
    }
    std::vector<Rml::byte> rgba(pixels.get(),
                                pixels.get() + index(dimensions.x) * index(dimensions.y) * 4);
    for (std::size_t i = 0; i < rgba.size(); i += 4) {
        for (std::size_t c = 0; c < 3; ++c) {
            rgba[i + c] = static_cast<Rml::byte>((rgba[i + c] * rgba[i + 3] + 127) / 255);
        }
    }
    return GenerateTexture({rgba.data(), rgba.size()}, dimensions);
}

Rml::TextureHandle SoftRender::GenerateTexture(Rml::Span<const Rml::byte> source,
                                               Rml::Vector2i dimensions) {
    textures_[++last_handle_] = {dimensions.x, dimensions.y, {source.begin(), source.end()}};
    return last_handle_;
}

void SoftRender::ReleaseTexture(Rml::TextureHandle texture) {
    textures_.erase(texture);
}

void SoftRender::EnableScissorRegion(bool enable) {
    scissor_on_ = enable;
}

void SoftRender::SetScissorRegion(Rml::Rectanglei region) {
    scissor_ = region;
}

void SoftRender::SetTransform(const Rml::Matrix4f* transform) {
    transformed_ = transform != nullptr;
    if (!transformed_) {
        return;
    }
    transform_ = *transform;
    // Whatever leaves the depth range is cut away on the GPU.
    const auto at = [&](int row, int column) { return transform_.GetColumn(column)[row]; };
    const bool flat = at(2, 0) == 0.0F && at(2, 1) == 0.0F && at(2, 3) == 0.0F &&
                      at(3, 0) == 0.0F && at(3, 1) == 0.0F && at(3, 3) == 1.0F;
    if (!flat) {
        unsupported_.insert("3D transforms");
    }
}

void SoftRender::EnableClipMask(bool enable) {
    if (enable) {
        unsupported_.insert("clip masks (clipping with rounded corners or under a transform)");
    }
}

Rml::LayerHandle SoftRender::PushLayer() {
    unsupported_.insert("layers (shadows, opacity of groups)");
    return 0;
}

Rml::CompiledFilterHandle SoftRender::CompileFilter(const Rml::String& name,
                                                    const Rml::Dictionary& /*parameters*/) {
    unsupported_.insert("filter " + name);
    return 0;
}

Rml::CompiledShaderHandle SoftRender::CompileShader(const Rml::String& name,
                                                    const Rml::Dictionary& /*parameters*/) {
    unsupported_.insert("shader " + name);
    return 0;
}

SoftRender::Rgba SoftRender::Texture::sample(Rml::Vector2f uv) const {
    const float x =
        std::clamp(uv.x * static_cast<float>(width) - 0.5F, 0.0F, static_cast<float>(width - 1));
    const float y =
        std::clamp(uv.y * static_cast<float>(height) - 0.5F, 0.0F, static_cast<float>(height - 1));
    const int left = static_cast<int>(x);
    const int top = static_cast<int>(y);
    const int right = std::min(left + 1, width - 1);
    const int bottom = std::min(top + 1, height - 1);
    const float across = x - static_cast<float>(left);
    const float down = y - static_cast<float>(top);
    Rgba out{};
    for (std::size_t c = 0; c < out.size(); ++c) {
        const auto texel = [&](int column, int row) {
            return static_cast<float>(rgba[(index(row) * index(width) + index(column)) * 4 + c]);
        };
        const float upper = std::lerp(texel(left, top), texel(right, top), across);
        const float lower = std::lerp(texel(left, bottom), texel(right, bottom), across);
        out[c] = std::lerp(upper, lower, down) / 255.0F;
    }
    return out;
}

Rml::Vector2f SoftRender::place(Rml::Vector2f position) const {
    if (!transformed_) {
        return position;
    }
    const Rml::Vector4f p = transform_ * Rml::Vector4f(position.x, position.y, 0.0F, 1.0F);
    return {p.x, p.y};
}

void SoftRender::RenderGeometry(Rml::CompiledGeometryHandle geometry, Rml::Vector2f translation,
                                Rml::TextureHandle texture) {
    const Geometry& shape = geometries_.at(geometry);
    const Texture* image = texture != 0 ? &textures_.at(texture) : nullptr;
    const auto beyond = [](float t) { return t < -0.001F || t > 1.001F; };
    if (image != nullptr && std::ranges::any_of(shape.vertices, [&](const Rml::Vertex& v) {
            return beyond(v.tex_coord.x) || beyond(v.tex_coord.y);
        })) {
        unsupported_.insert("repeated images");
    }
    const auto corner = [&](std::size_t i) {
        const Rml::Vertex& v = shape.vertices[index(shape.indices[i])];
        return Corner{
            place(v.position + translation),
            {static_cast<float>(v.colour.red) / 255.0F, static_cast<float>(v.colour.green) / 255.0F,
             static_cast<float>(v.colour.blue) / 255.0F,
             static_cast<float>(v.colour.alpha) / 255.0F},
            v.tex_coord};
    };
    for (std::size_t i = 0; i + 2 < shape.indices.size(); i += 3) {
        draw({corner(i), corner(i + 1), corner(i + 2)}, image);
    }
}

void SoftRender::draw(std::array<Corner, 3> corners, const Texture* texture) {
    if (edge(corners[0].at, corners[1].at, corners[2].at) < 0.0F) {
        std::swap(corners[1], corners[2]);
    }
    const auto& [a, b, c] = corners;
    const float area = edge(a.at, b.at, c.at);
    if (area == 0.0F) {
        return;
    }
    const Rml::Rectanglei window = Rml::Rectanglei::FromSize({width_, height_});
    const Rml::Rectanglei clip = scissor_on_ ? window.Intersect(scissor_) : window;
    const auto [min_x, max_x] = std::minmax({a.at.x, b.at.x, c.at.x});
    const auto [min_y, max_y] = std::minmax({a.at.y, b.at.y, c.at.y});
    const int left = std::max(clip.Left(), static_cast<int>(std::floor(min_x)));
    const int right = std::min(clip.Right(), static_cast<int>(std::ceil(max_x)));
    const int top = std::max(clip.Top(), static_cast<int>(std::floor(min_y)));
    const int bottom = std::min(clip.Bottom(), static_cast<int>(std::ceil(max_y)));
    for (int y = top; y < bottom; ++y) {
        for (int x = left; x < right; ++x) {
            const Rml::Vector2f p{static_cast<float>(x) + 0.5F, static_cast<float>(y) + 0.5F};
            const float across_a = edge(b.at, c.at, p);
            const float across_b = edge(c.at, a.at, p);
            const float across_c = edge(a.at, b.at, p);
            if (!covers(across_a, b.at, c.at) || !covers(across_b, c.at, a.at) ||
                !covers(across_c, a.at, b.at)) {
                continue;
            }
            const float wa = across_a / area;
            const float wb = across_b / area;
            const float wc = 1.0F - wa - wb;
            Rgba colour{};
            for (std::size_t i = 0; i < colour.size(); ++i) {
                colour[i] = a.colour[i] * wa + b.colour[i] * wb + c.colour[i] * wc;
            }
            if (texture != nullptr) {
                const Rgba texel = texture->sample(a.uv * wa + b.uv * wb + c.uv * wc);
                for (std::size_t i = 0; i < colour.size(); ++i) {
                    colour[i] *= texel[i];
                }
            }
            blend(x, y, colour);
        }
    }
}

void SoftRender::blend(int x, int y, const Rgba& colour) {
    const float alpha = std::clamp(colour[3], 0.0F, 1.0F);
    if (alpha == 0.0F) {
        return;
    }
    const std::size_t pixel = (index(y) * index(width_) + index(x)) * 3;
    for (std::size_t i = 0; i < 3; ++i) {
        // Decoded before the blending, as in shaders/rml.frag.
        const float light = to_linear(std::clamp(colour[i] / alpha, 0.0F, 1.0F));
        light_[pixel + i] = light * alpha + light_[pixel + i] * (1.0F - alpha);
    }
}

}  // namespace viper::tests
