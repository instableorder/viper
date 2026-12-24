// Models in the scene pass (row 16, DR-60): glTF models (asset/model.hpp)
// uploaded once, then drawn for each Scene::models instance in views that
// ask for features::kModels.
//
// Per model: one device-local vertex buffer (position, normal, uv,
// tangent: 48 bytes) and one index buffer for all meshes; textures in the
// material table (base colour and emission sRGB, others linear; PNG and
// JPEG get mipmaps made on the GPU, KTX2 brings its own); one
// gpu::ModelMaterial record per material in this pass's buffer (set 1).
//
// Each frame, extract() places every node with a mesh in ECEF (double),
// with hinge_ and slide_ poses applied; a view's draws push the node's
// transform relative to that view's reference eye. Opaque and masked parts
// draw first (back faces culled unless the material is double-sided), then
// blended parts, farthest first, without depth writes and without touching
// the scene target's alpha (the HUD mask).
//
// Not yet: LOD selection (only nodes without a _lodN suffix or with _lod0
// are drawn), culling, cast shadows, object motion vectors (models leave
// the velocity target alone, like the terrain).
//
// Display nodes (disp_<name>, the modelling guide) show the cockpit display
// image <name> (display_pass.hpp) over their uv as emitted light, on top of
// their material. hit_ nodes (click volumes) are never drawn. Parts with
// the material glass_hud are the HUD combiner: drawn with the blended parts,
// they mark the scene target's alpha as the HUD's mask (hud_pass.hpp).
#pragma once

#include "context.hpp"
#include "feature.hpp"
#include "shader_types.hpp"

#include <viper/render/renderer.hpp>

#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace viper::asset {
struct Model;
}

namespace viper::render {

class DisplayPass;

class ModelPass final : public Feature {
public:
    static constexpr std::uint32_t kMaxMaterials = 1024;

    // `displays`: where disp_ nodes find their images (null: none).
    explicit ModelPass(RenderContext& ctx, const DisplayPass* displays = nullptr);
    ~ModelPass() override;

    [[nodiscard]] bool ok() const noexcept { return ok_; }

    [[nodiscard]] std::optional<ModelId> add(const asset::Model& model, std::string_view name);
    void remove(ModelId id);

    [[nodiscard]] std::string_view name() const override { return "models"; }
    [[nodiscard]] FeatureMask bit() const override { return features::kModels; }
    [[nodiscard]] bool create_pipelines(const TargetFormat& format) override;
    void retain_pipelines(std::span<const TargetFormat> used) override;
    void extract(const Scene& scene, std::span<const CullView> cull, std::uint32_t slot) override;
    void scene_uses(std::vector<ImageUse>& images, std::vector<BufferAccess>& buffers) override;
    void draw_scene(PassContext& pass, const ViewContext& view) const override;
    // The blended parts, after the sky and the stress scene have drawn.
    void draw_blended(PassContext& pass, const ViewContext& view) const override;

private:
    struct Part {
        std::uint32_t first_index = 0;
        std::uint32_t index_count = 0;
        std::int32_t vertex_offset = 0;
        std::uint32_t material = 0;  // record in materials_
        bool blend = false;
        bool hud_glass = false;  // material glass_hud
        bool double_sided = false;
        bool tangents = false;
    };
    struct Node {
        int parent = -1;
        std::vector<int> children;
        int mesh = -1;
        bool drawn = false;  // not a lower level of detail
        int motion = 0;      // 0 none, 1 hinge, 2 slide
        sim::Vec3 translation;
        Mat3d rotation_scale;  // node rotation times scale
        Mat3d rotation;        // node rotation alone (for the motion axis)
        std::string display;   // disp_ nodes: the display's name
    };
    struct Loaded;
    struct Item {
        const Part* part = nullptr;
        const Loaded* model = nullptr;
        Mat3d basis;       // model node -> ECEF, with scale
        sim::Vec3 origin;  // ECEF
        double distance = 0.0;
        int display = -1;  // texture slot of the node's display image
        float luminance = 0.0F;
    };
    struct Pipes {
        VkPipeline opaque = VK_NULL_HANDLE;
        VkPipeline double_sided = VK_NULL_HANDLE;
        VkPipeline blend = VK_NULL_HANDLE;
        VkPipeline hud_glass = VK_NULL_HANDLE;
        void destroy(Gpu& gpu) {
            gpu.destroy_later(hud_glass);
            gpu.destroy_later(opaque);
            gpu.destroy_later(double_sided);
            gpu.destroy_later(blend);
        }
    };

    bool upload_images(const asset::Model& model, Loaded& out);
    bool upload_geometry(const asset::Model& model, Loaded& out);
    void draw(PassContext& pass, const ViewContext& view, const Pipes& pipes, VkPipeline pipe,
              const std::vector<Item>& items) const;

    RenderContext& ctx_;
    const DisplayPass* displays_;
    bool ok_ = false;
    VkDescriptorSetLayout set_layout_ = VK_NULL_HANDLE;
    VkDescriptorSet set_ = VK_NULL_HANDLE;
    VkPipelineLayout layout_ = VK_NULL_HANDLE;
    Buffer materials_;  // gpu::ModelMaterial records, host visible
    // Free records, shared with deferred frees that may run after the pass is gone.
    std::shared_ptr<std::vector<std::uint32_t>> free_materials_ =
        std::make_shared<std::vector<std::uint32_t>>();
    std::vector<std::unique_ptr<Loaded>> models_;  // by ModelId; null once removed
    std::vector<Item> opaque_;
    std::vector<Item> double_sided_;
    std::vector<Item> blend_;
    FormatCache<Pipes> pipes_;
};

}  // namespace viper::render
