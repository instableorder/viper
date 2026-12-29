// Model loader (row 16): glTF files built in memory load into body axes with
// the modelling guide's node roles, and what the guide rules out is refused.
#include "test_harness.hpp"

#include <viper/asset/ktx2.hpp>
#include <viper/asset/model.hpp>
#include <viper/asset/png_text.hpp>

#include <cmath>
#include <cstdint>
#include <cstring>
#include <string>
#include <vector>

using namespace viper;

namespace {

void put_u32(std::vector<std::uint8_t>& b, std::uint32_t v) {
    for (int i = 0; i < 4; ++i) {
        b.push_back(static_cast<std::uint8_t>(v >> (8 * i)));
    }
}

void put_u64(std::vector<std::uint8_t>& b, std::uint64_t v) {
    put_u32(b, static_cast<std::uint32_t>(v));
    put_u32(b, static_cast<std::uint32_t>(v >> 32));
}

void put_f32(std::vector<std::uint8_t>& b, float f) {
    std::uint32_t v = 0;
    std::memcpy(&v, &f, sizeof v);
    put_u32(b, v);
}

// One triangle with its corners on the glTF nose (+Z), right (-X) and up
// (+Y) axes, a PNG-signed image, under a parent node moved by (1, 2, 3).
std::vector<std::uint8_t> bin_chunk() {
    std::vector<std::uint8_t> b;
    for (float f : {0.f, 0.f, 1.f, -1.f, 0.f, 0.f, 0.f, 1.f, 0.f}) {
        put_f32(b, f);  // positions
    }
    for (int i = 0; i < 3; ++i) {
        for (float f : {0.f, 1.f, 0.f}) {
            put_f32(b, f);  // normals: glTF up
        }
    }
    for (int i : {0, 0, 1, 0, 2, 0, 0, 0}) {
        b.push_back(static_cast<std::uint8_t>(i));  // u16 indices
    }
    for (int c : {0x89, 0x50, 0x4E, 0x47, 0x0D, 0x0A, 0x1A, 0x0A}) {  // PNG signature
        b.push_back(static_cast<std::uint8_t>(c));
    }
    return b;
}

std::string json(const std::string& mode_attr = "", const std::string& extra = "",
                 bool normals = true) {
    const std::string attrs = normals ? R"("POSITION":0,"NORMAL":1)" : R"("POSITION":0)";
    return R"({"asset":{"version":"2.0"},"scene":0,"scenes":[{"nodes":[0]}],)" + extra +
           R"("nodes":[{"name":"body_lod0","children":[1],"translation":[1,2,3]},)"
           R"({"name":"hinge_canopy","mesh":0,"rotation":[0,0.70710678,0,0.70710678]}],)"
           R"("meshes":[{"name":"canopy","primitives":[{"attributes":{)" +
           attrs + R"(},"indices":2,"material":0)" + mode_attr +
           R"(}]}],)"
           R"("materials":[{"name":"glass","alphaMode":"BLEND","doubleSided":true,)"
           R"("pbrMetallicRoughness":{"baseColorFactor":[0.1,0.2,0.3,0.5],"metallicFactor":0,)"
           R"("roughnessFactor":0.1,"baseColorTexture":{"index":0}}}],)"
           R"("textures":[{"source":0}],"images":[{"bufferView":3,"mimeType":"image/png"}],)"
           R"("buffers":[{"byteLength":88}],"bufferViews":[)"
           R"({"buffer":0,"byteOffset":0,"byteLength":36},{"buffer":0,"byteOffset":36,"byteLength":36},)"
           R"({"buffer":0,"byteOffset":72,"byteLength":6},{"buffer":0,"byteOffset":80,"byteLength":8}],)"
           R"("accessors":[{"bufferView":0,"componentType":5126,"count":3,"type":"VEC3",)"
           R"("min":[-1,0,0],"max":[0,1,1]},)"
           R"({"bufferView":1,"componentType":5126,"count":3,"type":"VEC3"},)"
           R"({"bufferView":2,"componentType":5123,"count":3,"type":"SCALAR"}]})";
}

std::vector<std::uint8_t> glb(std::string j) {
    while (j.size() % 4 != 0) {
        j += ' ';
    }
    const std::vector<std::uint8_t> bin = bin_chunk();
    std::vector<std::uint8_t> b;
    put_u32(b, 0x46546C67);  // "glTF"
    put_u32(b, 2);
    put_u32(b, static_cast<std::uint32_t>(12 + 8 + j.size() + 8 + bin.size()));
    put_u32(b, static_cast<std::uint32_t>(j.size()));
    put_u32(b, 0x4E4F534A);  // JSON
    b.insert(b.end(), j.begin(), j.end());
    put_u32(b, static_cast<std::uint32_t>(bin.size()));
    put_u32(b, 0x004E4942);  // BIN
    b.insert(b.end(), bin.begin(), bin.end());
    return b;
}

bool near(float a, float b) {
    return std::fabs(a - b) < 1e-5f;
}

}  // namespace

VIPER_TEST("asset: glTF loads into body axes with node roles") {
    asset::Model m;
    std::string error;
    CHECK(asset::load_model(glb(json()), m, error));
    CHECK(error.empty());
    CHECK(m.nodes.size() == 2);
    CHECK(m.roots.size() == 1 && m.roots[0] == 0);
    CHECK(m.find("hinge_canopy") == 1);
    CHECK(m.nodes[1].parent == 0);
    CHECK(m.nodes[1].role == asset::NodeRole::hinge);
    CHECK(m.nodes[0].lod == 0);
    CHECK(m.triangle_count() == 1);

    // Nose, right and up corners land on body +x, +y and -z; normals point up.
    const asset::Primitive& p = m.meshes.at(0).primitives.at(0);
    const float expect[9] = {1, 0, 0, 0, 1, 0, 0, 0, -1};
    for (int i = 0; i < 9; ++i) {
        CHECK(near(p.positions[static_cast<std::size_t>(i)], expect[i]));
    }
    CHECK(near(p.normals[2], -1.0f));

    // glTF (1, 2, 3) is body (3, -1, -2). The child turns 90 degrees about
    // up: the nose ends up pointing left (body -y).
    const auto w = m.world_matrix(1);
    CHECK(near(w[12], 3.0f) && near(w[13], -1.0f) && near(w[14], -2.0f));
    CHECK(near(w[0], 0.0f) && near(w[1], -1.0f) && near(w[2], 0.0f));

    const asset::Material& mat = m.materials.at(0);
    CHECK(mat.alpha_mode == asset::AlphaMode::blend && mat.double_sided);
    CHECK(near(mat.roughness, 0.1f) && near(mat.base_color[3], 0.5f));
    CHECK(mat.base_color_image == 0);
    CHECK(m.images.at(0).format == asset::ImageFormat::png);
}

VIPER_TEST("asset: what the modelling guide rules out is refused") {
    asset::Model m;
    std::string error;
    CHECK(!asset::load_model(glb(json(R"(,"mode":1)")), m, error));
    CHECK(error.find("triangle") != std::string::npos);
    CHECK(!asset::load_model(glb(json("", "", false)), m, error));
    CHECK(error.find("NORMAL") != std::string::npos);
    CHECK(
        !asset::load_model(glb(json("", R"("extensionsUsed":["KHR_draco_mesh_compression"],)"
                                        R"("extensionsRequired":["KHR_draco_mesh_compression"],)")),
                           m, error));
    CHECK(error.find("KHR_draco") != std::string::npos);
    std::vector<std::uint8_t> cut = glb(json());
    cut.resize(cut.size() / 2);
    CHECK(!asset::load_model(cut, m, error));
    CHECK(!asset::load_model(std::filesystem::path("no-such-model.glb"), m, error));
}

VIPER_TEST("asset: node roles and LOD levels from names") {
    using asset::NodeRole;
    CHECK(asset::role_from_name("slide_canopy_l") == NodeRole::slide);
    CHECK(asset::role_from_name("disp_mfd_l") == NodeRole::display);
    CHECK(asset::role_from_name("pt_eye_design") == NodeRole::point);
    CHECK(asset::role_from_name("ctl_stick") == NodeRole::control);
    CHECK(asset::role_from_name("fuselage") == NodeRole::plain);
    CHECK(asset::lod_from_name("fuselage_lod3") == 3);
    CHECK(asset::lod_from_name("fuselage_lod4") == -1);
    CHECK(asset::lod_from_name("lod") == -1);
}

namespace {

std::vector<std::uint8_t> ktx2(std::uint32_t supercompression, std::uint32_t levels) {
    std::vector<std::uint8_t> b = {0xAB, 'K',  'T',  'X',  ' ',  '2',
                                   '0',  0xBB, '\r', '\n', 0x1A, '\n'};
    for (std::uint32_t v : {145u, 1u, 8u, 8u, 0u, 0u, 1u, levels, supercompression}) {
        put_u32(b, v);
    }
    for (int i = 0; i < 4; ++i) {
        put_u32(b, 0);  // DFD and key/value data
    }
    put_u64(b, 0);
    put_u64(b, 0);
    const std::uint64_t data = 80 + 24 * levels;
    put_u64(b, data + 16);  // level 0 (8 x 8 BC7 = 4 blocks), stored after level 1
    put_u64(b, 64);
    put_u64(b, 64);
    put_u64(b, data);  // level 1 (one block)
    put_u64(b, 16);
    put_u64(b, 16);
    b.resize(static_cast<std::size_t>(data + 80), 0);
    return b;
}

}  // namespace

VIPER_TEST("asset: KTX2 containers") {
    asset::Ktx2Info info;
    std::string error;
    CHECK(asset::parse_ktx2(ktx2(0, 2), info, error));
    CHECK(info.vk_format == 145 && info.width == 8 && info.height == 8);
    CHECK(info.levels.size() == 2 && info.levels[0].size == 64 && info.levels[1].offset == 128);
    CHECK(!asset::parse_ktx2(ktx2(2, 2), info, error));  // zstd
    CHECK(error.find("supercompression") != std::string::npos);
    std::vector<std::uint8_t> cut = ktx2(0, 2);
    cut.resize(150);
    CHECK(!asset::parse_ktx2(cut, info, error));
    CHECK(!asset::parse_ktx2(std::vector<std::uint8_t>(100, 0), info, error));
}

VIPER_TEST("asset: text in a PNG file is found again, and a broken file harms nobody") {
    // Signature and header of a 1 x 1 picture.
    std::vector<std::uint8_t> file{0x89, 'P', 'N', 'G', '\r', '\n', 0x1A, '\n', 0,    0,    0,
                                   13,   'I', 'H', 'D', 'R',  0,    0,    0,    1,    0,    0,
                                   0,    1,   8,   2,   0,    0,    0,    0x90, 0x77, 0x53, 0xDE};
    CHECK(file.size() == asset::kPngHeaderBytes);
    CHECK(!asset::png_text(file, "viper").has_value());
    const std::string text = "--view 36.1,-115.2,9800,20,-3 --clouds-weather decks";
    for (const auto& [keyword, words] :
         {std::pair<std::string, std::string>{"viper too", "another"}, {"viper", text}}) {
        const std::vector<std::uint8_t> chunk = asset::png_text_chunk(keyword, words);
        file.insert(file.end(), chunk.begin(), chunk.end());
    }
    const std::vector<std::uint8_t> end{0, 0, 0, 0, 'I', 'E', 'N', 'D', 0xAE, 0x42, 0x60, 0x82};
    file.insert(file.end(), end.begin(), end.end());
    CHECK(asset::png_text(file, "viper") == text);
    CHECK(asset::png_text(file, "viper too") == "another");
    CHECK(!asset::png_text(file, "vip").has_value());
    for (std::size_t cut = 0; cut + end.size() < file.size(); ++cut) {
        const auto found = asset::png_text(std::span{file}.first(cut), "viper");
        CHECK(!found.has_value() || found == text);
    }
    file[33] = 0xFF;  // a length far beyond the file
    CHECK(!asset::png_text(file, "viper").has_value());
}
