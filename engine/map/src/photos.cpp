#include "photos.hpp"

#include <viper/terrain/bc7.hpp>
#include <viper/terrain/tile.hpp>

#include <algorithm>
#include <cmath>
#include <span>
#include <string>
#include <utility>

// A copy of its own: the renderer has one too, but the map does without the renderer.
#define STB_IMAGE_IMPLEMENTATION
#define STB_IMAGE_STATIC
#define STBI_ONLY_JPEG
#define STBI_NO_STDIO
#include <stb_image.h>

namespace viper::map {

namespace {

constexpr auto kSide = static_cast<int>(terrain::kBc7TileSize);  // of a JPEG tile as well
constexpr int kChannels = 3;

std::vector<std::uint8_t> decode_jpeg(std::span<const std::uint8_t> bytes) {
    int width = 0;
    int height = 0;
    int channels = 0;
    stbi_uc* const pixels = stbi_load_from_memory(bytes.data(), static_cast<int>(bytes.size()),
                                                  &width, &height, &channels, kChannels);
    std::vector<std::uint8_t> rgb;
    if (pixels != nullptr && width == kSide && height == kSide) {
        rgb.assign(pixels, pixels + std::ptrdiff_t{kSide} * kSide * kChannels);
    }
    stbi_image_free(pixels);
    return rgb;
}

std::vector<std::uint8_t> decode_bc7(std::span<const std::uint8_t> bytes) {
    std::vector<std::uint8_t> blocks;
    std::vector<std::uint8_t> rgb;
    std::string error;
    if (!terrain::decode_bc7_tile(bytes, blocks, error) || !terrain::bc7_pixels(blocks, rgb)) {
        rgb.clear();
    }
    return rgb;
}

}  // namespace

Photos::Photos(const terrain::Theatre& theatre) : theatre_(&theatre) {
    const std::vector<terrain::TileRect>& levels = theatre.image_rects();
    if (!levels.empty()) {
        coarsest_ =
            static_cast<int>(std::ranges::min_element(levels, {}, &terrain::TileRect::z)->z);
    }
}

const Photos::Pixels& Photos::tile(const terrain::TileKey& key) {
    const auto found = tiles_.find(key);
    if (found != tiles_.end()) {
        return found->second;
    }
    if (tiles_.size() >= kMostTiles) {
        tiles_.clear();
    }
    Pixels pixels;
    std::vector<std::uint8_t> bytes;
    const bool covered = std::ranges::any_of(
        theatre_->image_rects(), [&](const terrain::TileRect& r) { return r.contains(key); });
    if (covered && theatre_->image_bytes(key, bytes)) {
        pixels = theatre_->image_bc7() ? decode_bc7(bytes) : decode_jpeg(bytes);
    }
    return tiles_.emplace(key, std::move(pixels)).first->second;
}

std::optional<Colour> Photos::at(double lat_deg, double lon_deg, double degrees_per_pixel) {
    const auto fine_enough =
        static_cast<int>(std::ceil(std::log2(terrain::span_deg(0) / kSide / degrees_per_pixel)));
    for (int z = std::max(fine_enough, coarsest_); z >= coarsest_; --z) {
        const double span = terrain::span_deg(z);
        const double x = (lon_deg + 180.0) / span;
        const double y = (90.0 - lat_deg) / span;
        const terrain::TileKey key{static_cast<std::uint32_t>(z), static_cast<std::uint32_t>(x),
                                   static_cast<std::uint32_t>(y)};
        const Pixels& pixels = tile(key);
        if (pixels.empty()) {
            continue;
        }
        const auto col = static_cast<std::size_t>((x - std::floor(x)) * kSide);
        const auto row = static_cast<std::size_t>((y - std::floor(y)) * kSide);
        const std::uint8_t* const p = &pixels[(row * kSide + col) * kChannels];
        return Colour{static_cast<double>(p[0]), static_cast<double>(p[1]),
                      static_cast<double>(p[2])};
    }
    return std::nullopt;
}

}  // namespace viper::map
