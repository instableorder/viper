#include "model_pass.hpp"

#include "display_pass.hpp"
#include "material_table.hpp"

#include <viper/asset/ktx2.hpp>
#include <viper/asset/model.hpp>
#include <viper/core/log.hpp>
#include <viper/render/terrain_renderer.hpp>

#include <algorithm>
#include <bit>
#include <cmath>
#include <cstring>
#include <stb_image.h>

namespace viper::render {

namespace {

struct Vertex {
    float pos[3];
    float normal[3];
    float uv[2];
    float tangent[4];
};
static_assert(sizeof(Vertex) == 48);

Mat3d quat_matrix(const std::array<float, 4>& q) {
    const sim::Quat sq{static_cast<double>(q[3]), static_cast<double>(q[0]),
                       static_cast<double>(q[1]), static_cast<double>(q[2])};
    return to_matrix(sim::normalized(sq));
}

Mat3d scale_columns(const Mat3d& m, const std::array<float, 3>& s) {
    Mat3d r = m;
    for (auto& row : r.r) {
        row = {row.x * static_cast<double>(s[0]), row.y * static_cast<double>(s[1]),
               row.z * static_cast<double>(s[2])};
    }
    return r;
}

// Rotation by `angle` about the unit axis `a` (Rodrigues).
Mat3d axis_angle(const sim::Vec3& a, double angle) {
    const double c = std::cos(angle);
    const double s = std::sin(angle);
    const double t = 1.0 - c;
    return Mat3d{{sim::Vec3{t * a.x * a.x + c, t * a.x * a.y - s * a.z, t * a.x * a.z + s * a.y},
                  sim::Vec3{t * a.x * a.y + s * a.z, t * a.y * a.y + c, t * a.y * a.z - s * a.x},
                  sim::Vec3{t * a.x * a.z - s * a.y, t * a.y * a.z + s * a.x, t * a.z * a.z + c}}};
}

const sim::Vec3 kAxis{static_cast<double>(asset::kMotionAxis[0]),
                      static_cast<double>(asset::kMotionAxis[1]),
                      static_cast<double>(asset::kMotionAxis[2])};

void barrier(VkCommandBuffer cmd, VkImage image, std::uint32_t mip, std::uint32_t count,
             VkImageLayout from, VkImageLayout to, VkPipelineStageFlags2 src_stage,
             VkAccessFlags2 src, VkPipelineStageFlags2 dst_stage, VkAccessFlags2 dst) {
    VkImageMemoryBarrier2 b{};
    b.sType = VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER_2;
    b.srcStageMask = src_stage;
    b.srcAccessMask = src;
    b.dstStageMask = dst_stage;
    b.dstAccessMask = dst;
    b.oldLayout = from;
    b.newLayout = to;
    b.srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
    b.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
    b.image = image;
    b.subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, mip, count, 0, 1};
    VkDependencyInfo d{};
    d.sType = VK_STRUCTURE_TYPE_DEPENDENCY_INFO;
    d.imageMemoryBarrierCount = 1;
    d.pImageMemoryBarriers = &b;
    vkCmdPipelineBarrier2(cmd, &d);
}

}  // namespace

struct ModelPass::Loaded {
    std::string name;
    Buffer vertices;
    Buffer indices;
    std::vector<Image> images;
    std::vector<std::uint32_t> slots;      // material table slot per image (kNone if none)
    std::vector<std::uint32_t> materials;  // record per material; [last] the default
    std::vector<std::vector<Part>> meshes;
    std::vector<Node> nodes;
    std::vector<int> roots;
};

ModelPass::ModelPass(RenderContext& ctx, const DisplayPass* displays)
    : ctx_(ctx), displays_(displays) {
    Gpu& g = ctx_.gpu();
    const BindingDesc bindings[] = {
        {0, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, VK_SHADER_STAGE_FRAGMENT_BIT}};
    set_layout_ = create_set_layout(g, bindings);
    layout_ = ctx_.pipeline_layout(set_layout_, true);
    set_ = ctx_.allocate(set_layout_);
    materials_ = g.create_buffer(sizeof(gpu::ModelMaterial) * kMaxMaterials,
                                 VK_BUFFER_USAGE_STORAGE_BUFFER_BIT, true, "model materials");
    if (set_ == VK_NULL_HANDLE || layout_ == VK_NULL_HANDLE || materials_.mapped == nullptr) {
        return;
    }
    DescriptorWriter()
        .buffer(0, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, materials_)
        .write(g.device(), set_);
    for (std::uint32_t i = kMaxMaterials; i > 0; --i) {
        free_materials_->push_back(i - 1);
    }
    ok_ = true;
}

ModelPass::~ModelPass() {
    for (std::size_t i = 0; i < models_.size(); ++i) {
        remove(static_cast<ModelId>(i));
    }
    Gpu& g = ctx_.gpu();
    pipes_.destroy_all(g);
    destroy_layout(g.device(), layout_);
    destroy_layout(g.device(), set_layout_);
    g.destroy_later(materials_);
}

bool ModelPass::upload_images(const asset::Model& model, Loaded& out) {
    Gpu& g = ctx_.gpu();
    std::vector<bool> srgb(model.images.size(), false);
    for (const asset::Material& m : model.materials) {
        for (int i : {m.base_color_image, m.emissive_image}) {
            if (i >= 0) {
                srgb[static_cast<std::size_t>(i)] = true;
            }
        }
    }
    out.slots.assign(model.images.size(), MaterialTable::kNone);
    for (std::size_t i = 0; i < model.images.size(); ++i) {
        const asset::Image& src = model.images[i];
        std::vector<std::uint8_t> pixels;
        std::vector<asset::Ktx2Level> levels;
        ImageDesc desc;
        std::string error;
        if (src.format == asset::ImageFormat::ktx2) {
            asset::Ktx2Info info;
            if (!asset::parse_ktx2(src.bytes, info, error)) {
                VIPER_LOG_WARN("render", "model {}: image {}: {}", out.name, src.name, error);
                continue;
            }
            desc.format = static_cast<VkFormat>(info.vk_format);
            desc.extent = {info.width, info.height, 1};
            desc.mips = static_cast<std::uint32_t>(info.levels.size());
            levels = info.levels;
        } else {
            int w = 0;
            int h = 0;
            int n = 0;
            stbi_uc* p = stbi_load_from_memory(src.bytes.data(), static_cast<int>(src.bytes.size()),
                                               &w, &h, &n, 4);
            if (p == nullptr) {
                VIPER_LOG_WARN("render", "model {}: cannot decode image {}", out.name, src.name);
                continue;
            }
            pixels.assign(p, p + static_cast<std::size_t>(w) * static_cast<std::size_t>(h) * 4);
            stbi_image_free(p);
            desc.format = srgb[i] ? VK_FORMAT_R8G8B8A8_SRGB : VK_FORMAT_R8G8B8A8_UNORM;
            desc.extent = {static_cast<std::uint32_t>(w), static_cast<std::uint32_t>(h), 1};
            desc.mips = static_cast<std::uint32_t>(std::bit_width(std::max<std::uint32_t>(
                static_cast<std::uint32_t>(w), static_cast<std::uint32_t>(h))));
        }
        desc.usage = VK_IMAGE_USAGE_SAMPLED_BIT | VK_IMAGE_USAGE_TRANSFER_DST_BIT |
                     VK_IMAGE_USAGE_TRANSFER_SRC_BIT;
        Image image = g.create_image(desc, out.name + " image " + std::to_string(i));
        const std::span<const std::uint8_t> bytes = levels.empty()
                                                        ? std::span<const std::uint8_t>(pixels)
                                                        : std::span<const std::uint8_t>(src.bytes);
        Buffer staging =
            g.create_buffer(bytes.size(), VK_BUFFER_USAGE_TRANSFER_SRC_BIT, true, "model staging");
        if (image.image == VK_NULL_HANDLE || staging.mapped == nullptr) {
            g.destroy(image);
            g.destroy(staging);
            VIPER_LOG_WARN("render", "model {}: image {} not uploaded (format {})", out.name,
                           src.name, static_cast<int>(desc.format));
            continue;
        }
        std::memcpy(staging.mapped, bytes.data(), bytes.size());
        constexpr VkImageLayout kDst = VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL;
        constexpr VkImageLayout kSrc = VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL;
        constexpr VkImageLayout kRead = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
        g.submit_now([&](VkCommandBuffer cmd) {
            barrier(cmd, image.image, 0, desc.mips, VK_IMAGE_LAYOUT_UNDEFINED, kDst,
                    VK_PIPELINE_STAGE_2_NONE, VK_ACCESS_2_NONE, VK_PIPELINE_STAGE_2_COPY_BIT,
                    VK_ACCESS_2_TRANSFER_WRITE_BIT);
            if (!levels.empty()) {
                for (std::uint32_t m = 0; m < desc.mips; ++m) {
                    VkBufferImageCopy r{};
                    r.bufferOffset = levels[m].offset;
                    r.imageSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, m, 0, 1};
                    r.imageExtent = {std::max(1U, desc.extent.width >> m),
                                     std::max(1U, desc.extent.height >> m), 1};
                    vkCmdCopyBufferToImage(cmd, staging.buffer, image.image, kDst, 1, &r);
                }
                barrier(cmd, image.image, 0, desc.mips, kDst, kRead, VK_PIPELINE_STAGE_2_COPY_BIT,
                        VK_ACCESS_2_TRANSFER_WRITE_BIT, VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT,
                        VK_ACCESS_2_SHADER_SAMPLED_READ_BIT);
                return;
            }
            VkBufferImageCopy r{};
            r.imageSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 0, 1};
            r.imageExtent = desc.extent;
            vkCmdCopyBufferToImage(cmd, staging.buffer, image.image, kDst, 1, &r);
            // Mipmaps: each level blitted from the one above it.
            auto w = static_cast<std::int32_t>(desc.extent.width);
            auto h = static_cast<std::int32_t>(desc.extent.height);
            for (std::uint32_t m = 1; m < desc.mips; ++m) {
                barrier(cmd, image.image, m - 1, 1, kDst, kSrc, VK_PIPELINE_STAGE_2_TRANSFER_BIT,
                        VK_ACCESS_2_TRANSFER_WRITE_BIT, VK_PIPELINE_STAGE_2_TRANSFER_BIT,
                        VK_ACCESS_2_TRANSFER_READ_BIT);
                VkImageBlit blit{};
                blit.srcSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, m - 1, 0, 1};
                blit.srcOffsets[1] = {w, h, 1};
                w = std::max(1, w / 2);
                h = std::max(1, h / 2);
                blit.dstSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, m, 0, 1};
                blit.dstOffsets[1] = {w, h, 1};
                vkCmdBlitImage(cmd, image.image, kSrc, image.image, kDst, 1, &blit,
                               VK_FILTER_LINEAR);
            }
            if (desc.mips > 1) {
                barrier(cmd, image.image, 0, desc.mips - 1, kSrc, kRead,
                        VK_PIPELINE_STAGE_2_TRANSFER_BIT, VK_ACCESS_2_TRANSFER_READ_BIT,
                        VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT,
                        VK_ACCESS_2_SHADER_SAMPLED_READ_BIT);
            }
            barrier(cmd, image.image, desc.mips - 1, 1, kDst, kRead,
                    VK_PIPELINE_STAGE_2_TRANSFER_BIT, VK_ACCESS_2_TRANSFER_WRITE_BIT,
                    VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT, VK_ACCESS_2_SHADER_SAMPLED_READ_BIT);
        });
        g.destroy(staging);
        image.layout = kRead;
        image.stage = VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT;
        image.access = VK_ACCESS_2_SHADER_SAMPLED_READ_BIT;
        out.slots[i] = ctx_.materials().add_texture(image.view);
        out.images.push_back(std::move(image));
    }
    return true;
}

bool ModelPass::upload_geometry(const asset::Model& model, Loaded& out) {
    std::vector<Vertex> vertices;
    std::vector<std::uint32_t> indices;
    out.meshes.resize(model.meshes.size());
    for (std::size_t mi = 0; mi < model.meshes.size(); ++mi) {
        for (const asset::Primitive& p : model.meshes[mi].primitives) {
            Part part;
            part.first_index = static_cast<std::uint32_t>(indices.size());
            part.index_count = static_cast<std::uint32_t>(p.indices.size());
            part.vertex_offset = static_cast<std::int32_t>(vertices.size());
            const std::size_t mat =
                p.material >= 0 ? static_cast<std::size_t>(p.material) : out.materials.size() - 1;
            part.material = out.materials[mat];
            if (p.material >= 0) {
                const asset::Material& m = model.materials[mat];
                part.blend = m.alpha_mode == asset::AlphaMode::blend;
                part.hud_glass = part.blend && m.name == "glass_hud";
                part.double_sided = m.double_sided;
            }
            part.tangents = !p.tangents.empty();
            for (std::size_t v = 0; v < p.vertex_count(); ++v) {
                Vertex x{};
                std::copy_n(&p.positions[3 * v], 3, x.pos);
                std::copy_n(&p.normals[3 * v], 3, x.normal);
                if (!p.uv0.empty()) {
                    std::copy_n(&p.uv0[2 * v], 2, x.uv);
                }
                if (part.tangents) {
                    std::copy_n(&p.tangents[4 * v], 4, x.tangent);
                }
                vertices.push_back(x);
            }
            indices.insert(indices.end(), p.indices.begin(), p.indices.end());
            out.meshes[mi].push_back(part);
        }
    }
    if (vertices.empty()) {
        return true;
    }
    Gpu& g = ctx_.gpu();
    const VkDeviceSize vbytes = vertices.size() * sizeof(Vertex);
    const VkDeviceSize ibytes = indices.size() * sizeof(std::uint32_t);
    out.vertices = g.create_buffer(
        vbytes, VK_BUFFER_USAGE_VERTEX_BUFFER_BIT | VK_BUFFER_USAGE_TRANSFER_DST_BIT, false,
        out.name + " vertices");
    out.indices =
        g.create_buffer(ibytes, VK_BUFFER_USAGE_INDEX_BUFFER_BIT | VK_BUFFER_USAGE_TRANSFER_DST_BIT,
                        false, out.name + " indices");
    Buffer staging =
        g.create_buffer(vbytes + ibytes, VK_BUFFER_USAGE_TRANSFER_SRC_BIT, true, "model staging");
    if (out.vertices.buffer == VK_NULL_HANDLE || out.indices.buffer == VK_NULL_HANDLE ||
        staging.mapped == nullptr) {
        g.destroy(staging);
        return false;
    }
    std::memcpy(staging.mapped, vertices.data(), vbytes);
    std::memcpy(static_cast<std::uint8_t*>(staging.mapped) + vbytes, indices.data(), ibytes);
    g.submit_now([&](VkCommandBuffer cmd) {
        const VkBufferCopy v{0, 0, vbytes};
        const VkBufferCopy i{vbytes, 0, ibytes};
        vkCmdCopyBuffer(cmd, staging.buffer, out.vertices.buffer, 1, &v);
        vkCmdCopyBuffer(cmd, staging.buffer, out.indices.buffer, 1, &i);
    });
    g.destroy(staging);
    // submit_now waited for the copies; the scene pass's vertex input
    // barrier comes from scene_uses().
    for (Buffer* b : {&out.vertices, &out.indices}) {
        b->stage = b->write_stage = VK_PIPELINE_STAGE_2_COPY_BIT;
        b->access = b->write_access = VK_ACCESS_2_TRANSFER_WRITE_BIT;
    }
    return true;
}

std::optional<ModelId> ModelPass::add(const asset::Model& model, std::string_view name) {
    if (!ok_ || model.materials.size() + 1 > free_materials_->size()) {
        VIPER_LOG_ERROR("render", "model {}: no room for its materials", name);
        return std::nullopt;
    }
    auto out = std::make_unique<Loaded>();
    out->name = name;
    upload_images(model, *out);
    auto slot = [&](int image) {
        return image >= 0 && out->slots[static_cast<std::size_t>(image)] != MaterialTable::kNone
                   ? static_cast<int>(out->slots[static_cast<std::size_t>(image)])
                   : -1;
    };
    std::vector<asset::Material> mats = model.materials;
    mats.emplace_back();  // the default material, for primitives without one
    auto* records = static_cast<gpu::ModelMaterial*>(materials_.mapped);
    for (const asset::Material& m : mats) {
        const std::uint32_t index = free_materials_->back();
        free_materials_->pop_back();
        gpu::ModelMaterial& r = records[index];
        r = {};
        r.base_color = {m.base_color[0], m.base_color[1], m.base_color[2], m.base_color[3]};
        r.emissive = {m.emissive[0], m.emissive[1], m.emissive[2], m.normal_scale};
        const int mode = m.alpha_mode == asset::AlphaMode::mask    ? VIPER_ALPHA_MASK
                         : m.alpha_mode == asset::AlphaMode::blend ? VIPER_ALPHA_BLEND
                                                                   : VIPER_ALPHA_OPAQUE;
        r.params = {m.metallic, m.roughness, m.alpha_cutoff, static_cast<float>(mode)};
        r.base_tex = slot(m.base_color_image);
        r.mr_tex = slot(m.metal_rough_image);
        r.normal_tex = slot(m.normal_image);
        r.occlusion_tex = slot(m.occlusion_image);
        r.emissive_tex = slot(m.emissive_image);
        out->materials.push_back(index);
    }
    if (!upload_geometry(model, *out)) {
        VIPER_LOG_ERROR("render", "model {}: cannot upload its geometry", name);
        models_.push_back(std::move(out));
        remove(static_cast<ModelId>(models_.size() - 1));
        return std::nullopt;
    }
    out->nodes.resize(model.nodes.size());
    for (std::size_t i = 0; i < model.nodes.size(); ++i) {
        const asset::Node& s = model.nodes[i];
        Node& n = out->nodes[i];
        n.parent = s.parent;
        n.children = s.children;
        n.mesh = s.mesh;
        n.drawn = s.lod <= 0 && s.role != asset::NodeRole::hit;
        n.motion =
            s.role == asset::NodeRole::hinge ? 1 : (s.role == asset::NodeRole::slide ? 2 : 0);
        n.translation = {static_cast<double>(s.translation[0]),
                         static_cast<double>(s.translation[1]),
                         static_cast<double>(s.translation[2])};
        n.rotation = quat_matrix(s.rotation);
        n.rotation_scale = scale_columns(n.rotation, s.scale);
        if (s.role == asset::NodeRole::display) {
            // disp_mfd_l, disp_mfd_l_lod0 -> mfd_l
            std::string_view d = std::string_view(s.name).substr(5);
            if (s.lod >= 0 && d.size() > 5) {
                d.remove_suffix(5);
            }
            n.display = d;
        }
    }
    out->roots = model.roots;
    VIPER_LOG_INFO("render", "model {}: {} nodes, {} triangles, {} images", name,
                   model.nodes.size(), model.triangle_count(), out->images.size());
    models_.push_back(std::move(out));
    return static_cast<ModelId>(models_.size() - 1);
}

void ModelPass::remove(ModelId id) {
    if (id >= models_.size() || !models_[id]) {
        return;
    }
    Loaded& m = *models_[id];
    Gpu& g = ctx_.gpu();
    for (std::uint32_t s : m.slots) {
        if (s != MaterialTable::kNone) {
            ctx_.materials().remove_texture(s);
        }
    }
    for (Image& image : m.images) {
        g.destroy_later(image);
    }
    g.destroy_later(m.vertices);
    g.destroy_later(m.indices);
    // Records are reused only once no frame in flight can read them.
    g.defer([list = free_materials_, records = m.materials] {
        list->insert(list->end(), records.begin(), records.end());
    });
    models_[id].reset();
}

bool ModelPass::create_pipelines(const TargetFormat& format) {
    if (pipes_.contains(format)) {
        return true;
    }
    Pipes pipes;
    GraphicsPipelineDesc p;
    p.vertex = "model.vert";
    const std::string shader = format.mesh_shader("model.frag");
    p.fragment = shader;
    p.layout = layout_;
    // glTF's counter-clockwise front faces stay counter-clockwise: the
    // body-axis conversion is a rotation, and Viper's projection keeps the
    // handedness (checked on the generated F-16: clockwise shows its inside).
    p.front = VK_FRONT_FACE_COUNTER_CLOCKWISE;
    p.color_formats = format.color_formats();
    p.write_masks = format.write_masks(false);
    p.depth_format = format.depth;
    p.view_mask = format.view_mask();
    p.samples = format.samples;
    p.bindings = {{0, sizeof(Vertex), VK_VERTEX_INPUT_RATE_VERTEX}};
    p.attributes = {{0, 0, VK_FORMAT_R32G32B32_SFLOAT, 0},
                    {1, 0, VK_FORMAT_R32G32B32_SFLOAT, 12},
                    {2, 0, VK_FORMAT_R32G32_SFLOAT, 24},
                    {3, 0, VK_FORMAT_R32G32B32A32_SFLOAT, 32}};
    pipes.opaque = create_graphics_pipeline(ctx_.gpu(), p);
    p.cull = VK_CULL_MODE_NONE;
    pipes.double_sided = create_graphics_pipeline(ctx_.gpu(), p);
    p.depth_write = false;
    p.blend = GraphicsPipelineDesc::Blend::Alpha;
    p.write_masks[0] = VK_COLOR_COMPONENT_R_BIT | VK_COLOR_COMPONENT_G_BIT |
                       VK_COLOR_COMPONENT_B_BIT;  // keep the HUD mask
    pipes.blend = create_graphics_pipeline(ctx_.gpu(), p);
    p.fragment = "model_hud_glass.frag";
    p.write_masks = format.write_masks(false);  // writes the HUD mask
    pipes.hud_glass = create_graphics_pipeline(ctx_.gpu(), p);
    const bool ok = pipes.opaque != VK_NULL_HANDLE && pipes.double_sided != VK_NULL_HANDLE &&
                    pipes.blend != VK_NULL_HANDLE && pipes.hud_glass != VK_NULL_HANDLE;
    pipes_.add(format, pipes);
    return ok;
}

void ModelPass::retain_pipelines(std::span<const TargetFormat> used) {
    pipes_.retain(ctx_.gpu(), used);
}

void ModelPass::extract(const Scene& scene, std::span<const CullView> cull,
                        std::uint32_t /*slot*/) {
    opaque_.clear();
    double_sided_.clear();
    blend_.clear();
    const sim::Vec3 eye = cull.empty() ? sim::Vec3{} : cull[0].eye;
    for (const ModelInstance& inst : scene.models) {
        if (inst.model >= models_.size() || !models_[inst.model]) {
            continue;
        }
        const Loaded& m = *models_[inst.model];
        // Depth first from the roots: each node's basis and origin in ECEF.
        struct Frame {
            int node;
            Mat3d basis;
            sim::Vec3 origin;
        };
        std::vector<Frame> stack;
        stack.reserve(m.roots.size());
        for (int r : m.roots) {
            stack.push_back({r, inst.body_to_ecef, inst.position});
        }
        while (!stack.empty()) {
            const Frame f = stack.back();
            stack.pop_back();
            const Node& n = m.nodes[static_cast<std::size_t>(f.node)];
            sim::Vec3 t = n.translation;
            Mat3d rs = n.rotation_scale;
            if (n.motion != 0) {
                for (const ModelPose& pose : inst.poses) {
                    if (pose.node != static_cast<std::uint32_t>(f.node)) {
                        continue;
                    }
                    const auto value = static_cast<double>(pose.value);
                    if (n.motion == 1) {
                        rs = n.rotation * axis_angle(kAxis, value) * n.rotation.transposed() * rs;
                    } else {
                        t = t + n.rotation * (kAxis * value);
                    }
                }
            }
            const Frame here{f.node, f.basis * rs, f.origin + f.basis * t};
            if (n.mesh >= 0 && n.drawn) {
                DisplayPass::Shown shown;  // slot -1: none
                if (!n.display.empty() && displays_ != nullptr) {
                    shown = displays_->find(n.display).value_or(shown);
                }
                for (const Part& part : m.meshes[static_cast<std::size_t>(n.mesh)]) {
                    Item item{&part, &m, here.basis, here.origin, sim::norm(here.origin - eye)};
                    item.display = shown.slot;
                    item.luminance = shown.luminance;
                    (part.blend          ? blend_
                     : part.double_sided ? double_sided_
                                         : opaque_)
                        .push_back(item);
                }
            }
            // glTF composes whole local matrices, scale included.
            for (int c : n.children) {
                stack.push_back({c, here.basis, here.origin});
            }
        }
    }
    std::sort(blend_.begin(), blend_.end(),
              [](const Item& a, const Item& b) { return a.distance > b.distance; });
}

void ModelPass::scene_uses(std::vector<ImageUse>& /*images*/, std::vector<BufferAccess>& buffers) {
    if (opaque_.empty() && double_sided_.empty() && blend_.empty()) {
        return;
    }
    buffers.push_back({&materials_, BufferUse::StorageReadGraphics});
    for (auto& m : models_) {
        if (m && m->vertices.buffer != VK_NULL_HANDLE) {
            buffers.push_back({&m->vertices, BufferUse::Vertex});
            buffers.push_back({&m->indices, BufferUse::Index});
        }
    }
}

void ModelPass::draw(PassContext& pass, const ViewContext& view, const Pipes& pipes,
                     VkPipeline pipe, const std::vector<Item>& items) const {
    if (pipe == VK_NULL_HANDLE || items.empty()) {
        return;
    }
    vkCmdBindPipeline(pass.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, pipe);
    VkPipeline bound_pipe = pipe;
    const VkDescriptorSet sets[] = {view.frame_set, set_, ctx_.materials().set()};
    vkCmdBindDescriptorSets(pass.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, layout_, 0, 3, sets, 0,
                            nullptr);
    const Loaded* bound = nullptr;
    for (const Item& it : items) {
        if (it.model != bound) {
            const VkDeviceSize zero = 0;
            vkCmdBindVertexBuffers(pass.cmd, 0, 1, &it.model->vertices.buffer, &zero);
            vkCmdBindIndexBuffer(pass.cmd, it.model->indices.buffer, 0, VK_INDEX_TYPE_UINT32);
            bound = it.model;
        }
        // Within the blended parts, the HUD combiner has its own pipeline.
        const VkPipeline want = it.part->hud_glass ? pipes.hud_glass : pipe;
        if (want != bound_pipe && want != VK_NULL_HANDLE) {
            vkCmdBindPipeline(pass.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, want);
            bound_pipe = want;
        }
        const sim::Vec3 t = it.origin - view.ref_eye;
        gpu::ModelPush push{};
        const auto row = [&](std::size_t i, double w) {
            const sim::Vec3& r = it.basis.r[i];
            return gpu::vec4{static_cast<float>(r.x), static_cast<float>(r.y),
                             static_cast<float>(r.z), static_cast<float>(w)};
        };
        push.row0 = row(0, t.x);
        push.row1 = row(1, t.y);
        push.row2 = row(2, t.z);
        push.material = static_cast<int>(it.part->material);
        push.has_tangents = it.part->tangents ? 1 : 0;
        push.display = it.display;
        push.display_luminance = it.luminance;
        vkCmdPushConstants(pass.cmd, layout_, VK_SHADER_STAGE_ALL, 0, sizeof(push), &push);
        vkCmdDrawIndexed(pass.cmd, it.part->index_count, 1, it.part->first_index,
                         it.part->vertex_offset, 0);
        ++pass.draws;
        pass.triangles += it.part->index_count / 3;
    }
}

void ModelPass::draw_scene(PassContext& pass, const ViewContext& view) const {
    const Pipes* p = pipes_.find(view.target.format);
    if (p == nullptr) {
        return;
    }
    draw(pass, view, *p, p->opaque, opaque_);
    draw(pass, view, *p, p->double_sided, double_sided_);
}

void ModelPass::draw_blended(PassContext& pass, const ViewContext& view) const {
    const Pipes* p = pipes_.find(view.target.format);
    if (p == nullptr) {
        return;
    }
    draw(pass, view, *p, p->blend, blend_);
}

}  // namespace viper::render
