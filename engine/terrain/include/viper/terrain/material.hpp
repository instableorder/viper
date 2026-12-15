// Surface material classes, one per terrain cell (DR-12). The bake
// (tools/terrain/viper_terrain/materials.py) writes the same numbers.
#pragma once

#include <cstdint>
#include <string_view>

namespace viper::terrain {

enum class Material : std::uint8_t {
    Unknown = 0,
    Water = 1,
    Runway = 2,
    Paved = 3,  // taxiways, aprons, roads (reserved until airfield layouts land)
    Built = 4,
    Bare = 5,  // bare ground, sand, rock, playa
    Shrub = 6,
    Grass = 7,
    Crop = 8,
    Trees = 9,
    Wetland = 10,
    Snow = 11,
};

inline constexpr int kMaterialCount = 12;

[[nodiscard]] constexpr std::string_view material_name(Material m) noexcept {
    constexpr std::string_view kNames[kMaterialCount] = {"unknown", "water", "runway",  "paved",
                                                         "built",   "bare",  "shrub",   "grass",
                                                         "crop",    "trees", "wetland", "snow"};
    const auto i = static_cast<int>(m);
    return i < kMaterialCount ? kNames[i] : std::string_view{"invalid"};
}

}  // namespace viper::terrain
