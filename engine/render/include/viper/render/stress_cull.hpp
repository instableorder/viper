// The stress feature's cull, in C++ (DR-56): the reference of what
// shaders/stress_cull.comp does on the GPU, and what builds its parameters.
// One cull per frame, against the union of the main view's eye frusta: a
// sphere is kept if any eye sees it. A distance limit drops instances of instanced
// meshes (the trees) that are too far; they shrink to nothing over the last
// `fade_fraction` of it, so the cull never pops one.
//
// An instance too small on screen to add anything to the ground's aerial photo
// is dropped as well (Instance::size, `min_pixels`). Over the last
// kSizeFadeFraction before that distance a building sinks into the ground; a
// ribbon is flat and just stops. Trees have no size and only the distance limit:
// a forest is seen as a mass, and they do not stand where the photo has them.
//
// Instances of unique meshes are culled by the block (stress_blocks.hpp). One that is too
// small by itself, in a block that is kept, the vertex shader folds away.
//
// Everything is in the scene frame (stress_content.hpp), float, with the
// same arithmetic as the shader so the two agree on every sphere that is not
// within rounding of a plane.
#pragma once

#include <viper/render/math.hpp>
#include <viper/render/stress_blocks.hpp>
#include <viper/render/stress_content.hpp>
#include <viper/render/terrain_renderer.hpp>

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

namespace viper::render::stress {

inline constexpr std::size_t kMaxEyes = 2;
inline constexpr std::size_t kPlanesPerEye = 6;  // left, right, up, down, near, (always inside)
inline constexpr float kSizeFadeFraction = 0.25F;

struct CullParams {
    // Eye i's planes at kPlanesPerEye * i: xyz the unit normal pointing into
    // the frustum, w the offset: inside if dot(n, p) + w >= 0.
    std::array<float4, kMaxEyes * kPlanesPerEye> planes{};
    float3 eye;  // the middle of the eyes
    std::uint32_t eyes = 0;
    float max_distance = 0.0F;  // of instanced meshes; 0: no limit
    float fade_fraction = 0.2F;
    // Metres of distance up to which each metre of an instance's size still
    // covers enough pixels; 0: no size limit.
    float size_reach = 0.0F;
    // The same for the full mesh of an instance that has a far mesh; 0: always the full one.
    float full_mesh_reach = 0.0F;
};

// Planes for the main view's cameras (one, or both eyes), in the scene frame.
// `max_distance` of instanced meshes, metres, 0 for none. `min_pixels` is the size on
// screen under which an instance is dropped, 0 for none; the pixels are those of
// the sharpest view, so render scale and headset count. Instances under `far_mesh_pixels`
// take their mesh's far mesh, 0 for never.
[[nodiscard]] CullParams make_cull_params(std::span<const CullView> eyes, const SceneFrame& frame,
                                          float max_distance, float fade_fraction,
                                          float min_pixels = 0.0F, float far_mesh_pixels = 0.0F);

// Inside or touching any eye's frustum.
[[nodiscard]] bool in_frusta(const CullParams& params, const Sphere& s) noexcept;
// Past the distance limit, if the mode has one (by the sphere's centre).
[[nodiscard]] bool too_far(const CullParams& params, MeshMode mode, const Sphere& s) noexcept;
// Under the size limit (by the sphere's centre).
[[nodiscard]] bool too_small(const CullParams& params, const Sphere& s, float size) noexcept;
// Small enough on screen for the far mesh, by the sphere's diameter.
[[nodiscard]] bool takes_far_mesh(const CullParams& params, const Sphere& s) noexcept;
// Whether an instance is drawn.
[[nodiscard]] bool visible(const CullParams& params, MeshMode mode, const Sphere& s,
                           float size) noexcept;
// Whether the cull keeps a block: always if one of its members is visible.
[[nodiscard]] bool keeps(const CullParams& params, const Block& block) noexcept;
// The same kind of factor as distance_fade, near the size limit: 1 up to
// (1 - kSizeFadeFraction) of its distance, 0 at it. Always 1 without a limit.
[[nodiscard]] float size_fade(const CullParams& params, const Sphere& s, float size) noexcept;
// Scale factor of an instance near the distance limit: 1 up to
// (1 - fade_fraction) of it, falling to 0 at the limit. Always 1 without a limit.
[[nodiscard]] float distance_fade(const CullParams& params, MeshMode mode,
                                  const Sphere& s) noexcept;

struct CullResult {
    std::vector<std::uint32_t> unique;     // instance indices, in instance order
    std::vector<std::uint32_t> instanced;  // the same, for Instanced meshes
    std::uint32_t far_count = 0;           // how many of `instanced` take their far mesh
};
// What the cull needs to know of a mesh.
struct MeshTraits {
    MeshMode mode = MeshMode::Unique;
    bool has_far_mesh = false;
};
[[nodiscard]] std::vector<MeshTraits> mesh_traits(const StressContent& content);
[[nodiscard]] CullResult cull_reference(const StressContent& content, const CullParams& params);
// The same over instances and the traits of each mesh (by Instance::mesh).
[[nodiscard]] CullResult cull_reference(std::span<const Instance> instances,
                                        std::span<const MeshTraits> meshes,
                                        const CullParams& params);

}  // namespace viper::render::stress
