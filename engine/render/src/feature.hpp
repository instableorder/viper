// One interface for everything the renderer draws (R2): terrain, the sky,
// the cockpit, the HUD, and later clouds, objects and shadows. Each frame
// every feature goes through the same three steps, in the renderer's fixed
// order:
//
//   1. extract: copy what it needs from the Scene (CPU only, no GPU work);
//   2. prepare: GPU work shared by all views, once per frame (uploads,
//      tables), within the frame's budget;
//   3. per view: say what it reads in the view's scene pass, draw into that
//      pass, add passes over the scene (before its resolve and tonemapping) and
//      on the view's output (after tonemapping).
//
// A view (renderer.hpp, ViewSpec) names the features it draws with a
// FeatureMask; a feature never sees a view that did not ask for it. Adding
// a feature is one class and one line in Renderer::Modules's feature list.
#pragma once

#include "context.hpp"
#include "view_target.hpp"

#include <viper/render/graph.hpp>
#include <viper/render/renderer.hpp>

#include <cstdint>
#include <span>
#include <string_view>
#include <vector>

namespace viper::render {

struct CullView;

// Step 2's limits for one frame.
struct PrepareBudget {
    double cpu_ms = 2.0;                    // time to spend staging data
    std::uint64_t upload_bytes = 24 << 20;  // bytes to copy to the GPU
};

struct PrepareContext {
    RenderGraph& graph;
    VkDescriptorSet frame_set;  // the first view's frame set (shared tables)
    std::uint32_t slot;         // frame in flight
    PrepareBudget budget;
};

// One view as the features see it in step 3.
struct ViewContext {
    RenderGraph& graph;
    std::string_view name;
    VkDescriptorSet frame_set;  // this view's frame set (its cameras)
    sim::Vec3 ref_eye;          // positions reach the GPU relative to this
    ViewTarget& target;
    std::uint32_t slot;
    bool sun_shadows = false;  // the frame set has the sun maps: draw with them
};

// A view's scene target, for features that lay something over the scene: its depth is resolved,
// its colour is not (Feature::add_overlay_passes).
struct OverlayContext {
    RenderGraph& graph;
    std::string_view name;
    VkDescriptorSet frame_set;           // this view's frame set (its cameras)
    std::span<const SceneView> cameras;  // one per layer of the target
    ViewTarget& target;
    std::uint32_t slot;
    const void* edge_rate;  // EdgeRate::next(), for passes into the target
};

// A view's output image, for features drawn after tonemapping.
struct OutputContext {
    RenderGraph& graph;
    VkDescriptorSet frame_set;
    ViewTarget& source;
    std::uint32_t layer;  // which camera (VR eye) of the view
    Image& output;
    VkExtent2D extent;
    std::uint32_t slot;
    bool headset;  // the output is a VR eye
};

class Feature {
public:
    Feature() = default;
    Feature(const Feature&) = delete;
    Feature& operator=(const Feature&) = delete;
    Feature(Feature&&) = delete;
    Feature& operator=(Feature&&) = delete;
    virtual ~Feature() = default;

    [[nodiscard]] virtual std::string_view name() const = 0;
    [[nodiscard]] virtual FeatureMask bit() const = 0;

    // Pipelines for a scene target format (kept per format; none are built
    // on a resize). False (logged) if one cannot be built.
    [[nodiscard]] virtual bool create_pipelines(const TargetFormat& /*format*/) { return true; }
    // Drop the pipelines of formats no view uses any more.
    virtual void retain_pipelines(std::span<const TargetFormat> /*used*/) {}
    // Pipelines for an output image format (features drawn on outputs).
    [[nodiscard]] virtual bool create_output_pipelines(VkFormat /*format*/) { return true; }

    // 1. What the feature needs from the scene; `cull` holds every camera
    //    of every view drawn this frame.
    virtual void extract(const Scene& /*scene*/, std::span<const CullView> /*cull*/,
                         std::uint32_t /*slot*/) {}
    // 2. Shared GPU work.
    virtual void prepare(PrepareContext& /*ctx*/) {}
    // 3a. What it reads in the view's scene pass.
    virtual void scene_uses(std::vector<ImageUse>& /*images*/,
                            std::vector<BufferAccess>& /*buffers*/) {}
    // 3b. Its draws in the view's scene pass (recorded inside the pass).
    virtual void draw_scene(PassContext& /*pass*/, const ViewContext& /*view*/) const {}
    // 3b'. Its blended draws in the same scene pass, after every feature's draw_scene: depth
    // writes are off for these, so anything drawn after them (sky, a far-plane scene) would
    // overwrite them wherever the depth test passes. Features draw in the reverse order here, the
    // nearest last: the cockpit's glass lies over all else.
    virtual void draw_blended(PassContext& /*pass*/, const ViewContext& /*view*/) const {}
    // 3c. Passes that lay something over the view's scene. Its depth is resolved by then, its
    // colour is not: with MSAA they draw into target.msaa, or the edges of what is before it would
    // hold what was there before.
    virtual void add_overlay_passes(OverlayContext& /*overlay*/) {}
    // 3d. Passes on the view's output, after tonemapping.
    virtual void add_output_passes(OutputContext& /*out*/) {}
};

}  // namespace viper::render
