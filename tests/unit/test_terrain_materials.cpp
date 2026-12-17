// Terrain detail material files (terrain plan PR 7): the reader accepts the
// layout tools/materials/build.py writes and refuses damaged files.
#include "test_harness.hpp"

#include <viper/render/terrain_materials.hpp>

#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <string>
#include <system_error>
#include <vector>

using namespace viper;

namespace {

void put_u32(std::vector<std::uint8_t>& b, std::uint32_t v) {
    for (int i = 0; i < 4; ++i) {
        b.push_back(static_cast<std::uint8_t>(v >> (8 * i)));
    }
}

void put_f32(std::vector<std::uint8_t>& b, float f) {
    std::uint32_t v = 0;
    std::memcpy(&v, &f, sizeof v);
    put_u32(b, v);
}

// Two 8 x 8 materials (4 mips): class 5 (bare) -> 0, 6 (shrub) -> 1, slope 1.
std::vector<std::uint8_t> sample_file() {
    std::vector<std::uint8_t> b = {'V', 'M', 'T', '1'};
    put_u32(b, 2);
    put_u32(b, 8);
    put_u32(b, 4);
    for (int c = 0; c < 16; ++c) {
        b.push_back(c == 5 ? 0 : (c == 6 ? 1 : 255));
    }
    b.push_back(1);
    b.insert(b.end(), 3, 0);
    for (int m = 0; m < 2; ++m) {
        std::string name = m == 0 ? "gravel" : "rock";
        name.resize(24, '\0');
        b.insert(b.end(), name.begin(), name.end());
        put_f32(b, 3.0F);
        put_f32(b, 0.2F);
        put_f32(b, 0.3F);
        put_f32(b, 0.4F);
        put_f32(b, 0.5F);
        put_f32(b, m == 0 ? 0.0F : 0.25F);  // gloss (0 in files before it)
    }
    const std::size_t tex = render::bc_texture_bytes(8, 4);
    for (std::size_t i = 0; i < 4 * tex; ++i) {
        b.push_back(static_cast<std::uint8_t>(i / tex));
    }
    return b;
}

bool load(const std::vector<std::uint8_t>& bytes, render::TerrainMaterialSet& set) {
    const std::filesystem::path p =
        std::filesystem::temp_directory_path() / "viper-test-materials.vmt";
    {
        std::ofstream f(p, std::ios::binary);
        f.write(reinterpret_cast<const char*>(bytes.data()),
                static_cast<std::streamsize>(bytes.size()));
    }
    std::string err;
    const bool ok = render::load_terrain_materials(p, set, err);
    std::error_code ec;
    std::filesystem::remove(p, ec);
    return ok;
}

}  // namespace

VIPER_TEST("terrain materials: a material file reads back as written") {
    CHECK(render::bc_texture_bytes(8, 4) == std::size_t{112});  // 4 + 1 + 1 + 1 blocks
    render::TerrainMaterialSet set;
    CHECK(load(sample_file(), set));
    CHECK(set.size == 8 && set.mips == 4 && set.entries.size() == 2);
    CHECK(set.entries[1].name == "rock");
    CHECK(set.entries[0].repeat_m == 3.0F && set.entries[0].mean_albedo[2] == 0.4F);
    CHECK(set.class_material[5] == 0 && set.class_material[6] == 1 &&
          set.class_material[0] == render::TerrainMaterialSet::kNone);
    CHECK(set.slope_material == 1);
    CHECK(set.entries[0].gloss == 0.0F && set.entries[1].gloss == 0.25F);
    CHECK(set.albedo(1)[0] == 2 && set.normal(1)[0] == 3 && set.normal(0)[0] == 1);
}

VIPER_TEST("terrain materials: damaged files are refused") {
    render::TerrainMaterialSet set;
    std::vector<std::uint8_t> b = sample_file();
    b.pop_back();
    CHECK(!load(b, set));
    b = sample_file();
    b[16 + 5] = 7;  // a class names a material the file does not have
    CHECK(!load(b, set));
    b = sample_file();
    b[12] = 3;  // mip count does not match the size
    CHECK(!load(b, set));
    b = sample_file();
    b[36 + 44 + 3] = 0x40;  // gloss above 1
    CHECK(!load(b, set));
    b = sample_file();
    b[0] = 'X';
    CHECK(!load(b, set));
}
