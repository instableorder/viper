// Cockpit display images (row 17, crude fight S9): each Scene::displays
// picture (MFD, DED) is drawn once a frame into an image of its own, before
// any view, as 2D lines with antialiased edges (one instanced quad each,
// like the HUD) added onto black. The images sit in the material table, so
// the placeholder cockpit and model nodes named disp_<name> sample them by
// slot (slot()) and add them as emitted light.
//
// A feature (feature.hpp, kDisplays) that draws nothing in a scene pass:
// prepare() adds one pass per display, and scene_uses() declares the
// images as read by every view that draws the cockpit or models, so the
// render graph puts the barriers in.
//
// Each image gets its mip chain every frame (blits), since the screens are
// often seen smaller than their images.
//
// Not yet: a refresh rate below the frame rate, filled areas, raster symbols, the screen's glass
// and its reflections.
#pragma once

#include "context.hpp"
#include "feature.hpp"

#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace viper::render {

class DisplayPass final : public Feature {
public:
    static constexpr std::uint32_t kMaxSegments = 16384;  // all displays together, per frame
    static constexpr VkFormat kFormat = VK_FORMAT_R8G8B8A8_SRGB;

    explicit DisplayPass(RenderContext& ctx);
    ~DisplayPass() override;

    [[nodiscard]] bool ok() const noexcept { return ok_; }

    [[nodiscard]] std::string_view name() const override { return "displays"; }
    [[nodiscard]] FeatureMask bit() const override { return features::kDisplays; }
    // Make and retire images by name, copy this frame's lines.
    void extract(const Scene& scene, std::span<const CullView> cull, std::uint32_t slot) override;
    // One pass per display: clear, draw its lines.
    void prepare(PrepareContext& ctx) override;
    void scene_uses(std::vector<ImageUse>& images, std::vector<BufferAccess>& buffers) override;

    // A display drawn this frame, as a surface shows it.
    struct Shown {
        int slot = -1;  // material table texture slot
        float luminance = 0.0F;
    };
    // Valid after extract(), for this frame.
    [[nodiscard]] std::optional<Shown> find(std::string_view name) const;

private:
    struct Display {
        std::string name;
        Image image;
        VkImageView target = VK_NULL_HANDLE;  // mip 0, which is drawn into
        std::uint32_t slot = 0;               // material table
        float luminance = 0.0F;
        float line_px = 1.0F;
        std::uint32_t first = 0;  // segments this frame
        std::uint32_t count = 0;
    };
    void retire(Display& d);

    RenderContext& ctx_;
    bool ok_ = false;
    std::array<Buffer, kFramesInFlight> segments_{};
    std::array<VkDescriptorSet, kFramesInFlight> sets_{};
    std::uint32_t slot_ = 0;  // frame in flight, from extract()
    VkDescriptorSetLayout set_layout_ = VK_NULL_HANDLE;
    VkPipelineLayout layout_ = VK_NULL_HANDLE;
    VkPipeline pipe_ = VK_NULL_HANDLE;
    std::vector<Display> displays_;
};

}  // namespace viper::render
