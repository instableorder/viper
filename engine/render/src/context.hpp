// What the renderer's feature modules share: the device helpers, the frame
// descriptor set layout (set 0 of every pipeline: the frame uniforms and the
// atmosphere tables), one descriptor pool, the common samplers, and the
// format of the scene target that every scene pipeline must match.
//
// Descriptor sets: set 0 is the frame set, written by the renderer once per
// frame in flight; set 1, where a module needs one, belongs to that module
// (its own images and buffers). Every pipeline layout has the same 64-byte
// push constant range for all stages.
#pragma once

#include <viper/render/gpu.hpp>
#include <viper/render/graph.hpp>

#include <algorithm>
#include <cstdint>
#include <memory>
#include <span>
#include <string_view>
#include <utility>
#include <vector>

namespace viper::render {

// Cameras drawn together into one target with multiview (a VR view's two
// eyes). A frame may have any number of views (Renderer, ViewSpec).
inline constexpr std::uint32_t kMaxViews = 2;
inline constexpr std::uint32_t kPushBytes = 128;  // every GPU has at least that
// Velocity target value where nothing moving was drawn (pixels; far
// beyond any real motion, and exact in half floats).
inline constexpr float kVelocityNone = 32768.0F;

// Set 0 bindings (shaders/common.glsl).
inline constexpr std::uint32_t kFrameUniforms = 0;
inline constexpr std::uint32_t kTransmittanceLut = 1;
inline constexpr std::uint32_t kMultiscatterLut = 2;
inline constexpr std::uint32_t kSkyviewLut = 3;
inline constexpr std::uint32_t kAerialLut = 4;
inline constexpr std::uint32_t kExposureBuffer = 5;
inline constexpr std::uint32_t kSkyIrradianceBuffer = 6;
// Written (main view only) once the stress scene's sun maps exist; only the
// shader variants that receive them use these two.
inline constexpr std::uint32_t kSunMaps = 7;
inline constexpr std::uint32_t kSunShadowBuffer = 8;
inline constexpr std::uint32_t kCloudShade = 9;
inline constexpr std::uint32_t kAirPlaces = 10;

// The scene target's formats: pipelines are built for these and rebuilt
// only when they change (never on a plain resize).
struct TargetFormat {
    VkFormat color = VK_FORMAT_R16G16B16A16_SFLOAT;
    VkFormat depth = VK_FORMAT_D32_SFLOAT;
    // Screen motion (pixels, previous frame to this one) of what moves
    // relative to the world; kVelocityNone where nothing wrote it (terrain,
    // sky: derive it from depth and the camera). UNDEFINED: no velocity
    // target (nothing reads it this frame).
    VkFormat velocity = VK_FORMAT_UNDEFINED;
    std::uint32_t views = 1;
    VkSampleCountFlagBits samples = VK_SAMPLE_COUNT_1_BIT;  // MSAA in the scene pass
    bool triangles = false;  // meshes show their triangles (shaders/triangles.glsl)

    [[nodiscard]] std::uint32_t view_mask() const noexcept { return (1U << views) - 1U; }
    // The fragment shader of a mesh, in the version for this.
    [[nodiscard]] std::string mesh_shader(std::string_view name) const {
        return std::string{name} + (triangles ? "+TRIANGLES" : "");
    }
    [[nodiscard]] bool has_velocity() const noexcept { return velocity != VK_FORMAT_UNDEFINED; }
    // The scene pass's colour attachments: colour, then velocity if any.
    [[nodiscard]] std::vector<VkFormat> color_formats() const {
        return has_velocity() ? std::vector<VkFormat>{color, velocity}
                              : std::vector<VkFormat>{color};
    }
    // Write masks to go with color_formats(): `writes_velocity` false for
    // pipelines that leave the velocity target alone (the static world).
    [[nodiscard]] std::vector<VkColorComponentFlags> write_masks(bool writes_velocity) const {
        constexpr VkColorComponentFlags kAll = VK_COLOR_COMPONENT_R_BIT | VK_COLOR_COMPONENT_G_BIT |
                                               VK_COLOR_COMPONENT_B_BIT | VK_COLOR_COMPONENT_A_BIT;
        if (!has_velocity()) {
            return {kAll};
        }
        return {kAll, writes_velocity ? VK_COLOR_COMPONENT_R_BIT | VK_COLOR_COMPONENT_G_BIT : 0U};
    }
    friend bool operator==(const TargetFormat&, const TargetFormat&) = default;
};

// The largest sample count at or below `wanted` that colour and depth
// attachments both support (1 if MSAA is not wanted).
[[nodiscard]] VkSampleCountFlagBits supported_samples(const Gpu& gpu, std::uint32_t wanted);

// Logs a failed Vulkan call; true on success.
bool vk_ok(VkResult r, std::string_view what);

class MaterialTable;

// Albedo of the ground beyond the theatre: the backdrop's material and the
// sphere the atmosphere tables see below the horizon (until backdrop data).
inline constexpr float kGroundAlbedo[3] = {0.35F, 0.30F, 0.24F};

class RenderContext {
public:
    explicit RenderContext(Gpu& gpu);
    RenderContext(const RenderContext&) = delete;
    RenderContext& operator=(const RenderContext&) = delete;
    RenderContext(RenderContext&&) = delete;
    RenderContext& operator=(RenderContext&&) = delete;
    ~RenderContext();

    [[nodiscard]] bool ok() const noexcept { return ok_; }
    [[nodiscard]] Gpu& gpu() const noexcept { return gpu_; }
    [[nodiscard]] VkDevice device() const noexcept { return gpu_.device(); }
    [[nodiscard]] VkDescriptorSetLayout frame_layout() const noexcept { return frame_layout_; }
    [[nodiscard]] VkSampler linear_clamp() const noexcept { return linear_clamp_; }
    // The bindless material table (set 2 of pipelines that ask for it).
    [[nodiscard]] MaterialTable& materials() const noexcept { return *materials_; }

    // A descriptor set from the shared pool (freed with the pool, or with
    // free_later()).
    [[nodiscard]] VkDescriptorSet allocate(VkDescriptorSetLayout layout);
    // Free a set once the frames in flight are done with it.
    void free_later(VkDescriptorSet& set);
    // Pipeline layout {frame set, `feature` set (may be null), and with
    // `materials` the material table} with the common push constant range.
    [[nodiscard]] VkPipelineLayout pipeline_layout(VkDescriptorSetLayout feature,
                                                   bool materials = false);

private:
    Gpu& gpu_;
    bool ok_ = false;
    std::unique_ptr<MaterialTable> materials_;
    VkDescriptorSetLayout frame_layout_ = VK_NULL_HANDLE;
    VkDescriptorPool pool_ = VK_NULL_HANDLE;
    VkSampler linear_clamp_ = VK_NULL_HANDLE;
};

// Pipelines kept per scene target format: views with different formats
// (a VR view's two layers, a one-layer display view) each get their own.
// `P` holds a feature's pipelines and has destroy(Gpu&) (deferred).
template <typename P>
class FormatCache {
public:
    [[nodiscard]] const P* find(const TargetFormat& f) const {
        for (const auto& [format, p] : entries_) {
            if (format == f) {
                return &p;
            }
        }
        return nullptr;
    }
    [[nodiscard]] bool contains(const TargetFormat& f) const { return find(f) != nullptr; }
    void add(const TargetFormat& f, P p) { entries_.emplace_back(f, std::move(p)); }
    // Destroy (deferred) the pipelines of formats no view uses any more.
    void retain(Gpu& gpu, std::span<const TargetFormat> used) {
        std::erase_if(entries_, [&](auto& e) {
            const bool keep = std::find(used.begin(), used.end(), e.first) != used.end();
            if (!keep) {
                e.second.destroy(gpu);
            }
            return !keep;
        });
    }
    void destroy_all(Gpu& gpu) {
        for (auto& e : entries_) {
            e.second.destroy(gpu);
        }
        entries_.clear();
    }

private:
    std::vector<std::pair<TargetFormat, P>> entries_;
};

// Destroy helpers that accept null handles and reset them.
void destroy_pipeline(VkDevice d, VkPipeline& p);
void destroy_layout(VkDevice d, VkPipelineLayout& l);
void destroy_layout(VkDevice d, VkDescriptorSetLayout& l);

}  // namespace viper::render
