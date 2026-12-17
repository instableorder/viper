// glTF 2.0 models in Viper's body axes (row 16, DR-60).
//
// load_model() reads a .glb or .gltf file (cgltf) into plain arrays: a node
// tree with local transforms, triangle meshes, metal-rough materials and the
// images' encoded bytes (PNG, JPEG or KTX2; decoding is the renderer's job).
//
// Frames. The modelling guide puts the aircraft in Blender with the nose
// along -Y, right along -X and up along +Z, origin at the flight-model
// reference point, in metres; Blender's glTF export writes that as nose +Z,
// right -X, up +Y. The loader turns every position, normal, tangent and
// node transform into body axes (x forward, y right, z down), the frame of
// the flight model and the renderer:
//
//     body = (gltf.z, -gltf.x, -gltf.y)
//
// That is a proper rotation, so node rotations are conjugated by it and
// triangle winding is kept.
//
// Node roles come from the name prefixes of the modelling guide (hinge_,
// slide_, ctl_, hit_, gauge_, disp_, lamp_, light_, pt_), the LOD level from
// a _lod0.._lod3 suffix. A hinge or slide node moves along its own axis
// kMotionAxis (Blender's Single Arrow empty points along its local +Z, which
// is local -z here); positive motion follows the right-hand rule about it.
#pragma once

#include <array>
#include <cstdint>
#include <filesystem>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace viper::asset {

enum class NodeRole : std::uint8_t {
    plain,
    hinge,    // hinge_: rotates about kMotionAxis
    slide,    // slide_: translates along kMotionAxis
    control,  // ctl_: a cockpit control the pilot moves
    hit,      // hit_: a pick volume for a control
    gauge,    // gauge_: a needle or drum driven by a value
    display,  // disp_: a surface that shows a render target (MFD, DED)
    lamp,     // lamp_: an indicator that lights up
    light,    // light_: an exterior or flood light
    point,    // pt_: a named point (eye, pylon, gun muzzle)
};

// The local axis that hinge_ and slide_ nodes move along, in body axes.
inline constexpr std::array<float, 3> kMotionAxis = {0.0f, 0.0f, -1.0f};

struct Node {
    std::string name;
    NodeRole role = NodeRole::plain;
    int lod = -1;  // 0..3 from a _lodN suffix, else -1
    int parent = -1;
    std::vector<int> children;
    int mesh = -1;
    std::array<float, 3> translation{0.0f, 0.0f, 0.0f};     // body axes, metres
    std::array<float, 4> rotation{0.0f, 0.0f, 0.0f, 1.0f};  // quaternion x, y, z, w
    std::array<float, 3> scale{1.0f, 1.0f, 1.0f};
};

// One triangle list. Every attribute array has one entry per vertex.
struct Primitive {
    std::vector<float> positions;  // xyz, body axes
    std::vector<float> normals;    // xyz, body axes
    std::vector<float> tangents;   // xyzw, body axes; empty if the file has none
    std::vector<float> uv0;        // uv; empty if the file has none
    std::vector<std::uint32_t> indices;
    int material = -1;

    [[nodiscard]] std::size_t vertex_count() const noexcept { return positions.size() / 3; }
};

struct Mesh {
    std::string name;
    std::vector<Primitive> primitives;
};

enum class AlphaMode : std::uint8_t { opaque, mask, blend };

// glTF metal-rough material. Texture slots index Model::images, -1 if none.
struct Material {
    std::string name;
    std::array<float, 4> base_color{1.0f, 1.0f, 1.0f, 1.0f};
    float metallic = 1.0f;
    float roughness = 1.0f;
    std::array<float, 3> emissive{0.0f, 0.0f,
                                  0.0f};  // factor times KHR_materials_emissive_strength
    float normal_scale = 1.0f;
    AlphaMode alpha_mode = AlphaMode::opaque;
    float alpha_cutoff = 0.5f;
    bool double_sided = false;
    int base_color_image = -1;
    int metal_rough_image = -1;
    int normal_image = -1;
    int occlusion_image = -1;
    int emissive_image = -1;
};

enum class ImageFormat : std::uint8_t { png, jpeg, ktx2 };

struct Image {
    std::string name;
    ImageFormat format = ImageFormat::png;
    std::vector<std::uint8_t> bytes;  // the file's bytes, still encoded
};

struct Model {
    std::vector<Node> nodes;
    std::vector<int> roots;  // nodes of the default scene without a parent
    std::vector<Mesh> meshes;
    std::vector<Material> materials;
    std::vector<Image> images;

    // Index of the first node with this exact name, or -1.
    [[nodiscard]] int find(std::string_view name) const noexcept;

    // Node's transform to the model's origin, column-major 4x4.
    [[nodiscard]] std::array<float, 16> world_matrix(int node) const;

    [[nodiscard]] std::size_t triangle_count() const noexcept;
};

// Loads a .glb or .gltf file (external buffers and images are read relative
// to it). False with a message if the file is missing, damaged or uses what
// the modelling guide rules out: skins, morph targets, non-triangle
// primitives, primitives without normals, or a required extension other
// than KHR_texture_basisu.
[[nodiscard]] bool load_model(const std::filesystem::path& path, Model& out, std::string& error);

// The same for a .glb or self-contained .gltf held in memory.
[[nodiscard]] bool load_model(std::span<const std::uint8_t> bytes, Model& out, std::string& error);

// Role and LOD level from a node name; exposed for the tests and tools.
[[nodiscard]] NodeRole role_from_name(std::string_view name) noexcept;
[[nodiscard]] int lod_from_name(std::string_view name) noexcept;

}  // namespace viper::asset
