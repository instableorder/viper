// Sharper terrain (proof of concept, --sharp-terrain): smooth bicubic
// heights from the baked posts, plus procedural "erosion" detail on steep
// rock only. Render side only: the sim still flies the baked surface, so the
// drawn rock can differ from the sim's by the detail's amplitude (at most
// about 30 m on slopes steeper than ~17 degrees; flat ground is unchanged).
#pragma once

#include <viper/terrain/theatre.hpp>

#include <array>
#include <cstdint>

namespace viper::render::detail {

// Posts of one theatre level around a tile, read through the theatre's
// cache; bicubic (Catmull-Rom) heights between them.
class PostSampler {
public:
    PostSampler(const terrain::Theatre& th, std::uint32_t level, std::uint32_t tile_x,
                std::uint32_t tile_y);

    // Height above the ellipsoid (m); false if the home tile is missing.
    [[nodiscard]] bool ok() const noexcept { return tiles_[4] != nullptr; }
    [[nodiscard]] double height(double lat_deg, double lon_deg) const;

private:
    [[nodiscard]] double post(std::int64_t row, std::int64_t col) const;

    std::uint32_t level_;
    std::int64_t row0_, col0_;  // global post index of the home tile's first post
    std::array<const terrain::HeightTile*, 9> tiles_{};  // 3 x 3 around the home tile
};

// Procedural detail height (m) at a place, from the base surface's slope
// there (dh/dx east, dh/dy north, metres per metre). Only wavelengths of at
// least `min_wavelength_m` are added (fading in over one octave), so coarse
// nodes get the same low octaves as fine ones and nothing pops.
[[nodiscard]] double erosion(double lat_deg, double lon_deg, double gx, double gy,
                             double min_wavelength_m);

// Share of the detail at this slope: 0 on gentle ground, 1 on steep rock.
[[nodiscard]] double rock_mask(double slope);

}  // namespace viper::render::detail
