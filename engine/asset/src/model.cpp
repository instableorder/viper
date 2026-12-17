#include <viper/asset/model.hpp>

#include <algorithm>
#include <cgltf.h>
#include <cmath>
#include <cstring>
#include <fstream>
#include <memory>
#include <string_view>

namespace viper::asset {

namespace {

using Vec3 = std::array<float, 3>;

// glTF (nose +Z, right -X, up +Y) to body axes (x forward, y right, z down).
Vec3 to_body(const float* v) {
    return {v[2], -v[0], -v[1]};
}

struct DataDeleter {
    void operator()(cgltf_data* d) const { cgltf_free(d); }
};
using DataPtr = std::unique_ptr<cgltf_data, DataDeleter>;

const char* result_text(cgltf_result r) {
    switch (r) {
        case cgltf_result_data_too_short: return "file is too short";
        case cgltf_result_unknown_format: return "not a glTF or GLB file";
        case cgltf_result_invalid_json: return "invalid JSON";
        case cgltf_result_invalid_gltf: return "invalid glTF";
        case cgltf_result_file_not_found: return "file not found";
        case cgltf_result_io_error: return "read error";
        case cgltf_result_out_of_memory: return "out of memory";
        case cgltf_result_legacy_gltf: return "glTF 1.0 is not supported";
        default: return "cannot load";
    }
}

// Rotation and scale from a column-major matrix without shear.
void decompose(const float* m, Node& n) {
    n.translation = {m[12], m[13], m[14]};
    Vec3 s{};
    for (std::size_t c = 0; c < 3; ++c) {
        s[c] = std::sqrt(m[4 * c] * m[4 * c] + m[4 * c + 1] * m[4 * c + 1] +
                         m[4 * c + 2] * m[4 * c + 2]);
    }
    const float det = m[0] * (m[5] * m[10] - m[9] * m[6]) - m[4] * (m[1] * m[10] - m[9] * m[2]) +
                      m[8] * (m[1] * m[6] - m[5] * m[2]);
    if (det < 0.0f) {
        s[0] = -s[0];
    }
    n.scale = s;
    auto r = [&](std::size_t row, std::size_t col) {
        return s[col] != 0.0f ? m[4 * col + row] / s[col] : 0.0f;
    };
    const float trace = r(0, 0) + r(1, 1) + r(2, 2);
    std::array<float, 4> q{};
    if (trace > 0.0f) {
        const float k = 0.5f / std::sqrt(trace + 1.0f);
        q = {(r(2, 1) - r(1, 2)) * k, (r(0, 2) - r(2, 0)) * k, (r(1, 0) - r(0, 1)) * k, 0.25f / k};
    } else if (r(0, 0) > r(1, 1) && r(0, 0) > r(2, 2)) {
        const float k = 2.0f * std::sqrt(1.0f + r(0, 0) - r(1, 1) - r(2, 2));
        q = {0.25f * k, (r(0, 1) + r(1, 0)) / k, (r(0, 2) + r(2, 0)) / k, (r(2, 1) - r(1, 2)) / k};
    } else if (r(1, 1) > r(2, 2)) {
        const float k = 2.0f * std::sqrt(1.0f + r(1, 1) - r(0, 0) - r(2, 2));
        q = {(r(0, 1) + r(1, 0)) / k, 0.25f * k, (r(1, 2) + r(2, 1)) / k, (r(0, 2) - r(2, 0)) / k};
    } else {
        const float k = 2.0f * std::sqrt(1.0f + r(2, 2) - r(0, 0) - r(1, 1));
        q = {(r(0, 2) + r(2, 0)) / k, (r(1, 2) + r(2, 1)) / k, 0.25f * k, (r(1, 0) - r(0, 1)) / k};
    }
    n.rotation = q;
}

bool read_vec(const cgltf_accessor* acc, std::size_t comps, std::vector<float>& out) {
    if (acc == nullptr || cgltf_num_components(acc->type) != comps) {
        return false;
    }
    out.resize(acc->count * comps);
    return cgltf_accessor_unpack_floats(acc, out.data(), out.size()) == out.size();
}

void convert_xyz(std::vector<float>& v, std::size_t stride) {
    for (std::size_t i = 0; i + 2 < v.size(); i += stride) {
        const Vec3 b = to_body(&v[i]);
        std::copy(b.begin(), b.end(), v.begin() + static_cast<std::ptrdiff_t>(i));
    }
}

bool load_primitive(const cgltf_data* data, const cgltf_primitive& p, Primitive& out,
                    std::string& error) {
    if (p.type != cgltf_primitive_type_triangles) {
        error = "only triangle primitives are supported";
        return false;
    }
    if (p.targets_count > 0) {
        error = "morph targets (shape keys) are not allowed";
        return false;
    }
    if (p.has_draco_mesh_compression) {
        error = "Draco compression is not allowed";
        return false;
    }
    const cgltf_accessor* pos = nullptr;
    const cgltf_accessor* nrm = nullptr;
    const cgltf_accessor* tan = nullptr;
    const cgltf_accessor* uv = nullptr;
    for (cgltf_size i = 0; i < p.attributes_count; ++i) {
        const cgltf_attribute& a = p.attributes[i];
        if (a.type == cgltf_attribute_type_position) {
            pos = a.data;
        }
        if (a.type == cgltf_attribute_type_normal) {
            nrm = a.data;
        }
        if (a.type == cgltf_attribute_type_tangent) {
            tan = a.data;
        }
        if (a.type == cgltf_attribute_type_texcoord && a.index == 0) {
            uv = a.data;
        }
    }
    if (!read_vec(pos, 3, out.positions)) {
        error = "primitive has no usable POSITION";
        return false;
    }
    if (!read_vec(nrm, 3, out.normals) || nrm->count != pos->count) {
        error = "primitive has no usable NORMAL (export with normals)";
        return false;
    }
    if (tan != nullptr && (!read_vec(tan, 4, out.tangents) || tan->count != pos->count)) {
        error = "primitive has a damaged TANGENT";
        return false;
    }
    if (uv != nullptr && (!read_vec(uv, 2, out.uv0) || uv->count != pos->count)) {
        error = "primitive has a damaged TEXCOORD_0";
        return false;
    }
    convert_xyz(out.positions, 3);
    convert_xyz(out.normals, 3);
    convert_xyz(out.tangents, 4);

    if (p.indices != nullptr) {
        out.indices.resize(p.indices->count);
        for (cgltf_size i = 0; i < p.indices->count; ++i) {
            out.indices[i] = static_cast<std::uint32_t>(cgltf_accessor_read_index(p.indices, i));
        }
    } else {
        out.indices.resize(pos->count);
        for (std::uint32_t i = 0; i < out.indices.size(); ++i) {
            out.indices[i] = i;
        }
    }
    if (out.indices.size() % 3 != 0) {
        error = "triangle list index count is not a multiple of 3";
        return false;
    }
    const std::size_t verts = out.vertex_count();
    if (std::any_of(out.indices.begin(), out.indices.end(),
                    [verts](std::uint32_t i) { return i >= verts; })) {
        error = "index out of range";
        return false;
    }
    out.material =
        p.material != nullptr ? static_cast<int>(cgltf_material_index(data, p.material)) : -1;
    return true;
}

int image_of(const cgltf_data* data, const cgltf_texture_view& view) {
    const cgltf_texture* t = view.texture;
    if (t == nullptr) {
        return -1;
    }
    const cgltf_image* img =
        t->has_basisu && t->basisu_image != nullptr ? t->basisu_image : t->image;
    return img != nullptr ? static_cast<int>(cgltf_image_index(data, img)) : -1;
}

Material load_material(const cgltf_data* data, const cgltf_material& m) {
    Material out;
    out.name = m.name != nullptr ? m.name : "";
    if (m.has_pbr_metallic_roughness) {
        const cgltf_pbr_metallic_roughness& pbr = m.pbr_metallic_roughness;
        std::copy_n(pbr.base_color_factor, 4, out.base_color.begin());
        out.metallic = pbr.metallic_factor;
        out.roughness = pbr.roughness_factor;
        out.base_color_image = image_of(data, pbr.base_color_texture);
        out.metal_rough_image = image_of(data, pbr.metallic_roughness_texture);
    }
    const float strength = m.has_emissive_strength ? m.emissive_strength.emissive_strength : 1.0f;
    for (std::size_t i = 0; i < 3; ++i) {
        out.emissive[i] = m.emissive_factor[i] * strength;
    }
    out.normal_scale = m.normal_texture.scale;
    out.normal_image = image_of(data, m.normal_texture);
    out.occlusion_image = image_of(data, m.occlusion_texture);
    out.emissive_image = image_of(data, m.emissive_texture);
    out.alpha_mode = m.alpha_mode == cgltf_alpha_mode_mask    ? AlphaMode::mask
                     : m.alpha_mode == cgltf_alpha_mode_blend ? AlphaMode::blend
                                                              : AlphaMode::opaque;
    out.alpha_cutoff = m.alpha_cutoff;
    out.double_sided = m.double_sided;
    return out;
}

bool read_file(const std::filesystem::path& path, std::vector<std::uint8_t>& out) {
    std::ifstream f(path, std::ios::binary);
    if (!f) {
        return false;
    }
    out.assign(std::istreambuf_iterator<char>(f), std::istreambuf_iterator<char>());
    return true;
}

bool load_image(const cgltf_image& img, const std::filesystem::path& base, Image& out,
                std::string& error) {
    out.name = img.name != nullptr ? img.name : (img.uri != nullptr ? img.uri : "");
    if (img.buffer_view != nullptr) {
        const auto* p = static_cast<const std::uint8_t*>(cgltf_buffer_view_data(img.buffer_view));
        if (p == nullptr) {
            error = "image '" + out.name + "' has no data";
            return false;
        }
        out.bytes.assign(p, p + img.buffer_view->size);
    } else if (img.uri != nullptr && std::strncmp(img.uri, "data:", 5) != 0 && !base.empty()) {
        std::string uri = img.uri;
        cgltf_decode_uri(uri.data());
        uri.resize(std::strlen(uri.c_str()));
        if (!read_file(base / std::filesystem::path(std::u8string(
                                  reinterpret_cast<const char8_t*>(uri.data()), uri.size())),
                       out.bytes)) {
            error = "cannot read image file '" + uri + "'";
            return false;
        }
    } else {
        error = "image '" + out.name + "' must be in the GLB or a file next to the glTF";
        return false;
    }
    const auto& b = out.bytes;
    if (b.size() >= 8 && b[0] == 0x89 && b[1] == 'P' && b[2] == 'N' && b[3] == 'G') {
        out.format = ImageFormat::png;
    } else if (b.size() >= 3 && b[0] == 0xFF && b[1] == 0xD8 && b[2] == 0xFF) {
        out.format = ImageFormat::jpeg;
    } else if (b.size() >= 12 && b[0] == 0xAB && b[1] == 'K' && b[5] == '2' && b[6] == '0') {
        out.format = ImageFormat::ktx2;
    } else {
        error = "image '" + out.name + "' is not PNG, JPEG or KTX2";
        return false;
    }
    return true;
}

bool convert(const cgltf_data* data, const std::filesystem::path& base, Model& out,
             std::string& error) {
    for (cgltf_size i = 0; i < data->extensions_required_count; ++i) {
        if (std::string_view(data->extensions_required[i]) != "KHR_texture_basisu") {
            error = std::string("required extension ") + data->extensions_required[i] +
                    " is not supported";
            return false;
        }
    }
    if (data->skins_count > 0) {
        error = "skins (armatures) are not allowed; use hinge_ and slide_ nodes";
        return false;
    }
    Model m;
    m.images.resize(data->images_count);
    for (cgltf_size i = 0; i < data->images_count; ++i) {
        if (!load_image(data->images[i], base, m.images[i], error)) {
            return false;
        }
    }
    for (cgltf_size i = 0; i < data->materials_count; ++i) {
        m.materials.push_back(load_material(data, data->materials[i]));
    }
    m.meshes.resize(data->meshes_count);
    for (cgltf_size i = 0; i < data->meshes_count; ++i) {
        const cgltf_mesh& src = data->meshes[i];
        Mesh& mesh = m.meshes[i];
        mesh.name = src.name != nullptr ? src.name : "";
        mesh.primitives.resize(src.primitives_count);
        for (cgltf_size p = 0; p < src.primitives_count; ++p) {
            if (!load_primitive(data, src.primitives[p], mesh.primitives[p], error)) {
                error.insert(0, "mesh '" + mesh.name + "': ");
                return false;
            }
        }
    }
    m.nodes.resize(data->nodes_count);
    for (cgltf_size i = 0; i < data->nodes_count; ++i) {
        const cgltf_node& src = data->nodes[i];
        Node& n = m.nodes[i];
        n.name = src.name != nullptr ? src.name : "";
        n.role = role_from_name(n.name);
        n.lod = lod_from_name(n.name);
        n.parent =
            src.parent != nullptr ? static_cast<int>(cgltf_node_index(data, src.parent)) : -1;
        for (cgltf_size c = 0; c < src.children_count; ++c) {
            n.children.push_back(static_cast<int>(cgltf_node_index(data, src.children[c])));
        }
        n.mesh = src.mesh != nullptr ? static_cast<int>(cgltf_mesh_index(data, src.mesh)) : -1;
        if (src.has_matrix) {
            decompose(src.matrix, n);
        } else {
            if (src.has_translation) {
                std::copy_n(src.translation, 3, n.translation.begin());
            }
            if (src.has_rotation) {
                std::copy_n(src.rotation, 4, n.rotation.begin());
            }
            if (src.has_scale) {
                std::copy_n(src.scale, 3, n.scale.begin());
            }
        }
        n.translation = to_body(n.translation.data());
        const Vec3 qv = to_body(n.rotation.data());
        n.rotation = {qv[0], qv[1], qv[2], n.rotation[3]};
        n.scale = {n.scale[2], n.scale[0], n.scale[1]};
    }
    const cgltf_scene* scene =
        data->scene != nullptr ? data->scene : (data->scenes_count > 0 ? data->scenes : nullptr);
    if (scene != nullptr) {
        for (cgltf_size i = 0; i < scene->nodes_count; ++i) {
            m.roots.push_back(static_cast<int>(cgltf_node_index(data, scene->nodes[i])));
        }
    } else {
        for (std::size_t i = 0; i < m.nodes.size(); ++i) {
            if (m.nodes[i].parent < 0) {
                m.roots.push_back(static_cast<int>(i));
            }
        }
    }
    out = std::move(m);
    return true;
}

bool finish(cgltf_result r, cgltf_data* raw, const char* path, const std::filesystem::path& base,
            Model& out, std::string& error) {
    DataPtr data(raw);
    cgltf_options options{};
    if (r == cgltf_result_success) {
        r = cgltf_load_buffers(&options, data.get(), path);
    }
    if (r == cgltf_result_success) {
        r = cgltf_validate(data.get());
    }
    if (r != cgltf_result_success) {
        error = result_text(r);
        return false;
    }
    return convert(data.get(), base, out, error);
}

}  // namespace

NodeRole role_from_name(std::string_view name) noexcept {
    struct Prefix {
        std::string_view text;
        NodeRole role;
    };
    static constexpr Prefix kPrefixes[] = {
        {"hinge_", NodeRole::hinge}, {"slide_", NodeRole::slide}, {"ctl_", NodeRole::control},
        {"hit_", NodeRole::hit},     {"gauge_", NodeRole::gauge}, {"disp_", NodeRole::display},
        {"lamp_", NodeRole::lamp},   {"light_", NodeRole::light}, {"pt_", NodeRole::point},
    };
    for (const Prefix& p : kPrefixes) {
        if (name.starts_with(p.text)) {
            return p.role;
        }
    }
    return NodeRole::plain;
}

int lod_from_name(std::string_view name) noexcept {
    if (name.size() >= 5) {
        const std::string_view tail = name.substr(name.size() - 5);
        if (tail.starts_with("_lod") && tail[4] >= '0' && tail[4] <= '3') {
            return tail[4] - '0';
        }
    }
    return -1;
}

int Model::find(std::string_view name) const noexcept {
    for (std::size_t i = 0; i < nodes.size(); ++i) {
        if (nodes[i].name == name) {
            return static_cast<int>(i);
        }
    }
    return -1;
}

std::array<float, 16> Model::world_matrix(int node) const {
    auto local = [](const Node& n) {
        const auto [x, y, z, w] = n.rotation;
        const Vec3& s = n.scale;
        return std::array<float, 16>{(1 - 2 * (y * y + z * z)) * s[0],
                                     2 * (x * y + z * w) * s[0],
                                     2 * (x * z - y * w) * s[0],
                                     0,
                                     2 * (x * y - z * w) * s[1],
                                     (1 - 2 * (x * x + z * z)) * s[1],
                                     2 * (y * z + x * w) * s[1],
                                     0,
                                     2 * (x * z + y * w) * s[2],
                                     2 * (y * z - x * w) * s[2],
                                     (1 - 2 * (x * x + y * y)) * s[2],
                                     0,
                                     n.translation[0],
                                     n.translation[1],
                                     n.translation[2],
                                     1};
    };
    auto mul = [](const std::array<float, 16>& a, const std::array<float, 16>& b) {
        std::array<float, 16> r{};
        for (std::size_t c = 0; c < 4; ++c) {
            for (std::size_t row = 0; row < 4; ++row) {
                float sum = 0.0f;
                for (std::size_t k = 0; k < 4; ++k) {
                    sum += a[4 * k + row] * b[4 * c + k];
                }
                r[4 * c + row] = sum;
            }
        }
        return r;
    };
    std::array<float, 16> m = local(nodes.at(static_cast<std::size_t>(node)));
    for (int p = nodes[static_cast<std::size_t>(node)].parent; p >= 0;
         p = nodes[static_cast<std::size_t>(p)].parent) {
        m = mul(local(nodes[static_cast<std::size_t>(p)]), m);
    }
    return m;
}

std::size_t Model::triangle_count() const noexcept {
    std::size_t n = 0;
    for (const Mesh& mesh : meshes) {
        for (const Primitive& p : mesh.primitives) {
            n += p.indices.size() / 3;
        }
    }
    return n;
}

bool load_model(const std::filesystem::path& path, Model& out, std::string& error) {
    const std::string utf8 = path.string();
    cgltf_options options{};
    cgltf_data* raw = nullptr;
    const cgltf_result r = cgltf_parse_file(&options, utf8.c_str(), &raw);
    if (!finish(r, raw, utf8.c_str(), path.parent_path(), out, error)) {
        error = path.string() + ": " + error;
        return false;
    }
    return true;
}

bool load_model(std::span<const std::uint8_t> bytes, Model& out, std::string& error) {
    cgltf_options options{};
    cgltf_data* raw = nullptr;
    const cgltf_result r = cgltf_parse(&options, bytes.data(), bytes.size(), &raw);
    return finish(r, raw, nullptr, {}, out, error);
}

}  // namespace viper::asset
