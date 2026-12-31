// A theatre's aerial photographs, sampled anywhere.
#pragma once

#include <viper/terrain/theatre.hpp>

#include <array>
#include <cstddef>
#include <cstdint>
#include <map>
#include <optional>
#include <vector>

namespace viper::map {

using Colour = std::array<double, 3>;  // red, green and blue, 0 to 255

class Photos {
public:
    explicit Photos(const terrain::Theatre& theatre);

    // From the coarsest photographs that are fine enough for pixels of this size, or the next
    // coarser ones where those are missing. Nothing where there are none at all.
    [[nodiscard]] std::optional<Colour> at(double lat_deg, double lon_deg,
                                           double degrees_per_pixel);

private:
    using Pixels = std::vector<std::uint8_t>;  // empty: missing or unreadable
    const Pixels& tile(const terrain::TileKey& key);

    static constexpr std::size_t kMostTiles = 128;  // 25 MB

    const terrain::Theatre* theatre_;
    int coarsest_ = 0;  // level of the theatre's photographs
    std::map<terrain::TileKey, Pixels> tiles_;
};

}  // namespace viper::map
