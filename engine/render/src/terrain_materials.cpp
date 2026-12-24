#include <viper/render/terrain_materials.hpp>

#include <algorithm>
#include <bit>
#include <cstring>
#include <fstream>
#include <iterator>

namespace viper::render {

std::size_t bc_texture_bytes(std::uint32_t size, std::uint32_t mips) noexcept {
    std::size_t n = 0;
    for (std::uint32_t m = 0, s = size; m < mips; ++m, s = std::max(1U, s / 2)) {
        const std::size_t b = std::max(1U, s / 4);
        n += b * b * 16;
    }
    return n;
}

std::size_t TerrainMaterialSet::texture_bytes() const noexcept {
    return bc_texture_bytes(size, mips);
}

namespace {

std::uint32_t u32(const std::uint8_t* p) {
    return static_cast<std::uint32_t>(p[0]) | (static_cast<std::uint32_t>(p[1]) << 8U) |
           (static_cast<std::uint32_t>(p[2]) << 16U) | (static_cast<std::uint32_t>(p[3]) << 24U);
}

float f32(const std::uint8_t* p) {
    const std::uint32_t v = u32(p);
    float f = 0.0F;
    std::memcpy(&f, &v, sizeof f);
    return f;
}

}  // namespace

bool load_terrain_materials(const std::filesystem::path& path, TerrainMaterialSet& out,
                            std::string& error) {
    out = {};
    std::ifstream f(path, std::ios::binary);
    if (!f) {
        error = "cannot open";
        return false;
    }
    std::vector<std::uint8_t> bytes((std::istreambuf_iterator<char>(f)),
                                    std::istreambuf_iterator<char>());
    constexpr std::size_t kHeader = 36;
    constexpr std::size_t kRecord = 48;
    if (bytes.size() < kHeader || std::memcmp(bytes.data(), "VMT1", 4) != 0) {
        error = "not a terrain material file (VMT1)";
        return false;
    }
    const std::uint8_t* p = bytes.data();
    const std::uint32_t n = u32(p + 4);
    out.size = u32(p + 8);
    out.mips = u32(p + 12);
    if (n == 0 || n > TerrainMaterialSet::kMaxMaterials || out.size < 4 ||
        (out.size & (out.size - 1)) != 0 || out.size > 4096 ||
        out.mips != static_cast<std::uint32_t>(std::bit_width(out.size))) {
        error = "bad header";
        return false;
    }
    std::copy_n(p + 16, 16, out.class_material.begin());
    out.slope_material = p[32];
    for (std::uint8_t& m : out.class_material) {
        if (m != TerrainMaterialSet::kNone && m >= n) {
            error = "class table names a missing material";
            return false;
        }
    }
    if (out.slope_material != TerrainMaterialSet::kNone && out.slope_material >= n) {
        error = "slope material missing";
        return false;
    }
    const std::size_t tex = out.texture_bytes();
    const std::size_t want = kHeader + (std::size_t{n} * kRecord) + (std::size_t{2} * n * tex);
    if (bytes.size() != want) {
        error = "size " + std::to_string(bytes.size()) + " bytes, expected " + std::to_string(want);
        return false;
    }
    for (std::uint32_t i = 0; i < n; ++i) {
        const std::uint8_t* r = p + kHeader + (std::size_t{i} * kRecord);
        TerrainMaterialSet::Entry e;
        const auto* name = reinterpret_cast<const char*>(r);
        e.name.assign(name, strnlen(name, 24));
        e.repeat_m = f32(r + 24);
        e.mean_albedo = {f32(r + 28), f32(r + 32), f32(r + 36)};
        e.mean_height = f32(r + 40);
        e.gloss = f32(r + 44);
        const bool good = e.repeat_m > 0.0F && e.repeat_m < 1000.0F &&
                          std::all_of(
                              e.mean_albedo.begin(), e.mean_albedo.end(),
                              [](float a) { return a >= 0.0F && a <= 1.0F; }) &&
                          e.gloss >= 0.0F && e.gloss <= 1.0F;
        if (!good) {
            error = "material " + e.name + ": bad record";
            return false;
        }
        out.entries.push_back(std::move(e));
    }
    out.blocks.assign(
        bytes.begin() + static_cast<std::ptrdiff_t>(kHeader + (std::size_t{n} * kRecord)),
        bytes.end());
    return true;
}

}  // namespace viper::render
