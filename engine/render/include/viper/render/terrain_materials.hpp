// Terrain detail materials (terrain plan PR 7, DR-54): the tiling textures
// drawn into the ground close up. tools/materials/build.py writes the file
// (layout in its header comment); the renderer loads it at start and maps
// each surface class to one of its materials.
#pragma once

#include <array>
#include <cstdint>
#include <filesystem>
#include <string>
#include <vector>

namespace viper::render {

struct TerrainMaterialSet {
    static constexpr std::uint32_t kMaxMaterials = 16;
    static constexpr std::uint8_t kNone = 255;

    struct Entry {
        std::string name;
        float repeat_m = 1.0F;               // metres per repeat of the texture
        std::array<float, 3> mean_albedo{};  // linear RGB, over the whole texture
        float mean_height = 0.5F;            // 0..1
        float gloss = 0.0F;                  // 0 matte (no sun glint) .. 1 mirror
    };

    std::uint32_t size = 0;  // texels per side of the largest mip
    std::uint32_t mips = 0;
    std::array<std::uint8_t, 16> class_material{};  // per surface class, kNone: none
    std::uint8_t slope_material = kNone;            // steep ground, kNone: none
    std::vector<Entry> entries;
    // Per material, every mip, largest first: BC7 albedo (alpha height),
    // then BC5 normal; texture_bytes() each.
    std::vector<std::uint8_t> blocks;

    [[nodiscard]] std::size_t texture_bytes() const noexcept;
    [[nodiscard]] const std::uint8_t* albedo(std::size_t i) const noexcept {
        return blocks.data() + (2 * i) * texture_bytes();
    }
    [[nodiscard]] const std::uint8_t* normal(std::size_t i) const noexcept {
        return blocks.data() + (2 * i + 1) * texture_bytes();
    }
};

// Bytes of one BC texture of `size` texels with `mips` levels (blocks of
// 16 bytes; levels under 4 x 4 take one block).
[[nodiscard]] std::size_t bc_texture_bytes(std::uint32_t size, std::uint32_t mips) noexcept;

// Read a .vmt file; false with a reason in `error` if it is not one.
bool load_terrain_materials(const std::filesystem::path& path, TerrainMaterialSet& out,
                            std::string& error);

}  // namespace viper::render
