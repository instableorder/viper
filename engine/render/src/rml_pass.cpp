#include "rml_pass.hpp"

#include <viper/core/log.hpp>

#include <algorithm>
#include <cstring>
#include <fstream>
#include <iterator>
#include <stb_image.h>
#include <vector>

namespace viper::render {

namespace {

// Matches PushBlock in shaders/rml.vert and rml.frag.
struct RmlPush {
    std::array<float, 16> transform;  // column-major
    std::array<float, 2> translation;
    std::uint32_t srgb_output;
    std::uint32_t pad;
};
static_assert(sizeof(RmlPush) == 80);

constexpr std::array<float, 16> kIdentity{1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
constexpr std::uint32_t kMaxTextures = 512;

// a * b, both column-major 4x4.
std::array<float, 16> multiply(const std::array<float, 16>& a, const std::array<float, 16>& b) {
    std::array<float, 16> out{};
    for (std::size_t c = 0; c < 4; ++c) {
        for (std::size_t r = 0; r < 4; ++r) {
            float s = 0.0F;
            for (std::size_t k = 0; k < 4; ++k) {
                s += a[k * 4 + r] * b[c * 4 + k];
            }
            out[c * 4 + r] = s;
        }
    }
    return out;
}

// RmlUi's handles are integers that hold our pointers.
template <typename T>
T* from_handle(std::uintptr_t handle) {
    return reinterpret_cast<T*>(handle);  // NOLINT(performance-no-int-to-ptr)
}

bool is_srgb(VkFormat f) {
    return f == VK_FORMAT_B8G8R8A8_SRGB || f == VK_FORMAT_R8G8B8A8_SRGB ||
           f == VK_FORMAT_A8B8G8R8_SRGB_PACK32;
}

}  // namespace

RmlPass::RmlPass(RenderContext& ctx) : ctx_(ctx) {
    Gpu& g = ctx_.gpu();
    const BindingDesc bindings[] = {
        {0, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, VK_SHADER_STAGE_FRAGMENT_BIT},
    };
    set_layout_ = create_set_layout(g, bindings);
    const VkDescriptorSetLayout sets[] = {set_layout_};
    layout_ = create_pipeline_layout(g, sets, sizeof(RmlPush));

    // Its own pool: one set per texture, freed one by one as RmlUi releases them.
    const VkDescriptorPoolSize size{VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, kMaxTextures};
    VkDescriptorPoolCreateInfo pi{};
    pi.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO;
    pi.flags = VK_DESCRIPTOR_POOL_CREATE_FREE_DESCRIPTOR_SET_BIT;
    pi.maxSets = kMaxTextures;
    pi.poolSizeCount = 1;
    pi.pPoolSizes = &size;
    if (set_layout_ == VK_NULL_HANDLE || layout_ == VK_NULL_HANDLE ||
        !vk_ok(vkCreateDescriptorPool(g.device(), &pi, nullptr, &pool_), "ui descriptor pool")) {
        return;
    }
    const std::uint8_t white[4] = {255, 255, 255, 255};
    white_ = create_texture(white, 1, 1, "ui white");
    transforms_.push_back(kIdentity);
    ok_ = white_ != nullptr;
}

RmlPass::~RmlPass() {
    Gpu& g = ctx_.gpu();
    const VkDevice d = g.device();
    if (white_ != nullptr) {
        g.destroy(white_->image);
        g.destroy(white_->staging);
        delete white_;
    }
    for (auto& [format, pipe] : pipes_) {
        destroy_pipeline(d, pipe);
    }
    if (pool_ != VK_NULL_HANDLE) {
        vkDestroyDescriptorPool(d, pool_, nullptr);
    }
    destroy_layout(d, layout_);
    destroy_layout(d, set_layout_);
}

VkPipeline RmlPass::pipeline_for(VkFormat format) {
    for (const auto& [f, p] : pipes_) {
        if (f == format) {
            return p;
        }
    }
    GraphicsPipelineDesc d;
    d.vertex = "rml.vert";
    d.fragment = "rml.frag";
    d.layout = layout_;
    d.bindings = {{0, sizeof(Rml::Vertex), VK_VERTEX_INPUT_RATE_VERTEX}};
    d.attributes = {
        {0, 0, VK_FORMAT_R32G32_SFLOAT, offsetof(Rml::Vertex, position)},
        {1, 0, VK_FORMAT_R8G8B8A8_UNORM, offsetof(Rml::Vertex, colour)},
        {2, 0, VK_FORMAT_R32G32_SFLOAT, offsetof(Rml::Vertex, tex_coord)},
    };
    d.cull = VK_CULL_MODE_NONE;
    d.depth_test = false;
    d.depth_write = false;
    d.blend = GraphicsPipelineDesc::Blend::Premultiplied;
    d.color_formats = {format};
    const VkPipeline pipe = create_graphics_pipeline(ctx_.gpu(), d);
    if (pipe == VK_NULL_HANDLE) {
        VIPER_LOG_ERROR("render", "ui: cannot build the pipeline");
    }
    pipes_.emplace_back(format, pipe);
    return pipe;
}

RmlPass::Texture* RmlPass::create_texture(const std::uint8_t* rgba, std::uint32_t width,
                                          std::uint32_t height, const char* name) {
    Gpu& g = ctx_.gpu();
    ImageDesc desc;
    desc.format = VK_FORMAT_R8G8B8A8_UNORM;  // sRGB-encoded; rml.frag decodes when needed
    desc.extent = {width, height, 1};
    desc.usage = VK_IMAGE_USAGE_SAMPLED_BIT | VK_IMAGE_USAGE_TRANSFER_DST_BIT;
    auto* t = new Texture{};
    t->image = g.create_image(desc, name);
    const VkDeviceSize bytes = VkDeviceSize{width} * height * 4;
    t->staging = g.create_buffer(bytes, VK_BUFFER_USAGE_TRANSFER_SRC_BIT, true, "ui staging");
    VkDescriptorSetAllocateInfo ai{};
    ai.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO;
    ai.descriptorPool = pool_;
    ai.descriptorSetCount = 1;
    ai.pSetLayouts = &set_layout_;
    if (t->image.image == VK_NULL_HANDLE || t->staging.mapped == nullptr ||
        !vk_ok(vkAllocateDescriptorSets(g.device(), &ai, &t->set), "ui texture set")) {
        g.destroy(t->image);
        g.destroy(t->staging);
        delete t;
        return nullptr;
    }
    std::memcpy(t->staging.mapped, rgba, bytes);
    not_uploaded_.push_back(t);
    DescriptorWriter()
        .image(0, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, t->image.view,
               VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL, ctx_.linear_clamp())
        .write(g.device(), t->set);
    return t;
}

void RmlPass::upload(VkCommandBuffer cmd, Texture& texture) {
    transition(cmd, texture.image, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL,
               VK_PIPELINE_STAGE_2_COPY_BIT, VK_ACCESS_2_TRANSFER_WRITE_BIT);
    VkBufferImageCopy region{};
    region.imageSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 0, 1};
    region.imageExtent = texture.image.extent;
    vkCmdCopyBufferToImage(cmd, texture.staging.buffer, texture.image.image,
                           VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, 1, &region);
    transition(cmd, texture.image, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL,
               VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT, VK_ACCESS_2_SHADER_SAMPLED_READ_BIT);
    ctx_.gpu().destroy_later(texture.staging);
}

Rml::CompiledGeometryHandle RmlPass::CompileGeometry(Rml::Span<const Rml::Vertex> vertices,
                                                     Rml::Span<const int> indices) {
    if (!ok_ || vertices.empty() || indices.empty()) {
        return 0;
    }
    const VkDeviceSize vbytes = vertices.size() * sizeof(Rml::Vertex);
    const VkDeviceSize index_offset = (vbytes + 3) & ~VkDeviceSize{3};
    const VkDeviceSize ibytes = indices.size() * sizeof(int);
    auto* geo = new Geometry{};
    // Host-visible: UI geometry is small and written once.
    geo->buffer = ctx_.gpu().create_buffer(
        index_offset + ibytes, VK_BUFFER_USAGE_VERTEX_BUFFER_BIT | VK_BUFFER_USAGE_INDEX_BUFFER_BIT,
        true, "ui geometry");
    if (geo->buffer.mapped == nullptr) {
        ctx_.gpu().destroy(geo->buffer);
        delete geo;
        return 0;
    }
    auto* bytes = static_cast<std::uint8_t*>(geo->buffer.mapped);
    std::memcpy(bytes, vertices.data(), vbytes);
    std::memcpy(bytes + index_offset, indices.data(), ibytes);
    geo->index_offset = index_offset;
    geo->index_count = static_cast<std::uint32_t>(indices.size());
    return reinterpret_cast<Rml::CompiledGeometryHandle>(geo);
}

void RmlPass::RenderGeometry(Rml::CompiledGeometryHandle geometry, Rml::Vector2f translation,
                             Rml::TextureHandle texture) {
    const auto* geo = from_handle<const Geometry>(geometry);
    if (geo == nullptr) {
        return;
    }
    const auto* tex = texture != 0 ? from_handle<const Texture>(texture) : white_;
    Draw d;
    d.buffer = geo->buffer.buffer;
    d.index_offset = geo->index_offset;
    d.index_count = geo->index_count;
    d.set = tex->set;
    d.translation = {translation.x, translation.y};
    d.scissor = scissor_;
    d.scissor_rect = scissor_rect_;
    d.transform = current_transform_;
    draws_.push_back(d);
}

void RmlPass::ReleaseGeometry(Rml::CompiledGeometryHandle geometry) {
    auto* geo = from_handle<Geometry>(geometry);
    if (geo == nullptr) {
        return;
    }
    ctx_.gpu().destroy_later(geo->buffer);  // a frame in flight may still draw it
    delete geo;
}

Rml::TextureHandle RmlPass::LoadTexture(Rml::Vector2i& dimensions, const Rml::String& source) {
    std::ifstream file{source, std::ios::binary};
    const std::vector<char> bytes{std::istreambuf_iterator<char>{file},
                                  std::istreambuf_iterator<char>{}};
    int w = 0;
    int h = 0;
    int n = 0;
    stbi_uc* pixels = bytes.empty()
                          ? nullptr
                          : stbi_load_from_memory(reinterpret_cast<const stbi_uc*>(bytes.data()),
                                                  static_cast<int>(bytes.size()), &w, &h, &n, 4);
    if (pixels == nullptr) {
        VIPER_LOG_WARN("render", "ui: cannot load image {}", source);
        return 0;
    }
    // RmlUi expects premultiplied alpha.
    for (std::size_t i = 0; i < static_cast<std::size_t>(w) * static_cast<std::size_t>(h); ++i) {
        stbi_uc* p = pixels + i * 4;
        for (std::size_t c = 0; c < 3; ++c) {
            p[c] = static_cast<stbi_uc>((p[c] * p[3] + 127) / 255);
        }
    }
    Texture* t = create_texture(pixels, static_cast<std::uint32_t>(w),
                                static_cast<std::uint32_t>(h), "ui image");
    stbi_image_free(pixels);
    if (t == nullptr) {
        return 0;
    }
    dimensions = {w, h};
    return reinterpret_cast<Rml::TextureHandle>(t);
}

Rml::TextureHandle RmlPass::GenerateTexture(Rml::Span<const Rml::byte> source,
                                            Rml::Vector2i dimensions) {
    if (!ok_ || dimensions.x <= 0 || dimensions.y <= 0 ||
        source.size() <
            static_cast<std::size_t>(dimensions.x) * static_cast<std::size_t>(dimensions.y) * 4) {
        return 0;
    }
    Texture* t = create_texture(source.data(), static_cast<std::uint32_t>(dimensions.x),
                                static_cast<std::uint32_t>(dimensions.y), "ui generated");
    return reinterpret_cast<Rml::TextureHandle>(t);
}

void RmlPass::ReleaseTexture(Rml::TextureHandle texture) {
    auto* t = from_handle<Texture>(texture);
    if (t == nullptr || t == white_) {
        return;
    }
    Gpu& g = ctx_.gpu();
    if (std::erase(not_uploaded_, t) > 0) {
        g.destroy(t->staging);
    }
    g.destroy_later(t->image);
    g.defer([device = g.device(), pool = pool_, set = t->set] {
        vkFreeDescriptorSets(device, pool, 1, &set);
    });
    delete t;
}

void RmlPass::EnableScissorRegion(bool enable) {
    scissor_ = enable;
}

void RmlPass::SetScissorRegion(Rml::Rectanglei region) {
    const int x = std::max(0, region.Left());
    const int y = std::max(0, region.Top());
    scissor_rect_.offset = {x, y};
    scissor_rect_.extent = {static_cast<std::uint32_t>(std::max(0, region.Right() - x)),
                            static_cast<std::uint32_t>(std::max(0, region.Bottom() - y))};
}

void RmlPass::SetTransform(const Rml::Matrix4f* transform) {
    if (transform == nullptr) {
        current_transform_ = 0;
        return;
    }
    std::array<float, 16> m{};
    std::memcpy(m.data(), transform->data(), sizeof(m));  // column-major (RmlUi's default)
    transforms_.push_back(m);
    current_transform_ = static_cast<std::uint32_t>(transforms_.size() - 1);
}

void RmlPass::add_pass(RenderGraph& graph, Image& output, VkExtent2D extent) {
    std::vector<Draw> draws = std::move(draws_);
    std::vector<std::array<float, 16>> transforms = std::move(transforms_);
    draws_.clear();
    transforms_.assign(1, kIdentity);
    current_transform_ = 0;
    if (!ok_ || draws.empty() || extent.width == 0 || extent.height == 0) {
        return;
    }
    const VkPipeline pipe = pipeline_for(output.format);
    if (pipe == VK_NULL_HANDLE) {
        return;
    }
    // Pixels (origin top left, y down) to clip space; Vulkan's clip y is down too.
    std::array<float, 16> proj = kIdentity;
    proj[0] = 2.0F / static_cast<float>(extent.width);
    proj[5] = 2.0F / static_cast<float>(extent.height);
    proj[12] = -1.0F;
    proj[13] = -1.0F;
    for (auto& t : transforms) {
        t = multiply(proj, t);
    }
    const std::uint32_t srgb = is_srgb(output.format) ? 1U : 0U;
    graph.add_pass(
        "ui", {{&output, Use::ColorWrite}},
        [this, pipe, &output, extent, srgb, draws = std::move(draws),
         transforms = std::move(transforms),
         uploads = std::exchange(not_uploaded_, {})](PassContext& c) {
            for (Texture* t : uploads) {
                upload(c.cmd, *t);
            }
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
            const VkViewport vp{
                0.0F, 0.0F, static_cast<float>(extent.width), static_cast<float>(extent.height),
                0.0F, 1.0F};
            vkCmdSetViewport(c.cmd, 0, 1, &vp);
            vkCmdBindPipeline(c.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, pipe);
            const VkRect2D full{{0, 0}, extent};
            for (const Draw& d : draws) {
                VkRect2D sc = d.scissor ? d.scissor_rect : full;
                sc.extent.width = std::min(
                    sc.extent.width,
                    extent.width - std::min(extent.width, static_cast<std::uint32_t>(sc.offset.x)));
                sc.extent.height =
                    std::min(sc.extent.height,
                             extent.height -
                                 std::min(extent.height, static_cast<std::uint32_t>(sc.offset.y)));
                if (sc.extent.width == 0 || sc.extent.height == 0) {
                    continue;
                }
                vkCmdSetScissor(c.cmd, 0, 1, &sc);
                vkCmdBindDescriptorSets(c.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, layout_, 0, 1,
                                        &d.set, 0, nullptr);
                const RmlPush push{transforms[d.transform], d.translation, srgb, 0};
                vkCmdPushConstants(c.cmd, layout_, VK_SHADER_STAGE_ALL, 0, sizeof(push), &push);
                const VkDeviceSize zero = 0;
                vkCmdBindVertexBuffers(c.cmd, 0, 1, &d.buffer, &zero);
                vkCmdBindIndexBuffer(c.cmd, d.buffer, d.index_offset, VK_INDEX_TYPE_UINT32);
                vkCmdDrawIndexed(c.cmd, d.index_count, 1, 0, 0, 0);
                ++c.draws;
                c.triangles += d.index_count / 3;
            }
            vkCmdEndRendering(c.cmd);
        });
}

}  // namespace viper::render
