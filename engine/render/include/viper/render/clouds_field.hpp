// The cloud field (features::kClouds): what the clouds are made of, generated at start by our own
// code and the same every time, on every platform.
//
//   shape    a volume that repeats every VIPER_CLOUDS_TILE_M: in each cell the distance to the
//            surface of heaps of balls, wider near the base;
//   map      a square of VIPER_CLOUDS_MAP_M (several copies of the shape) that leaves out, shrinks
//            and ages single clouds, so that no two copies look alike;
//   lanes    over the same square, how far it is to the next cloud, by height and direction;
//   detail   two tiling 3D noises, round billows and curled wisps, that move the surface.
//
// How the three make a density is in shaders/clouds_shape.h.
#pragma once

#include <viper/render/clouds_weather.hpp>

#include <cstdint>
#include <string_view>
#include <vector>

namespace viper::render::clouds {

// What kind of clouds the generator heaps up. Lengths in metres.
struct FieldStyle {
    std::string_view name;
    double coverage = 0.0;  // the share of the sky with cloud these look best at
    float base = 2000.0F;   // above the ellipsoid
    float thickness = 0.0F;
    // Share of the ground the clouds of one copy take, by their circles, and with the spare ones
    // that appear when a larger coverage is asked for.
    float cover = 0.0F;
    float spare_cover = 0.6F;
    float radius_min = 0.0F;
    float radius_max = 0.0F;
    float size_power = 1.5F;      // the larger, the more small ones
    float aspect = 0.8F;          // height over radius
    float stretch = 1.0F;         // how much longer than wide, about its root
    float height_spread = 0.35F;  // of the height, up and down
    float turret = 0.45F;         // radius of a rising column over the cloud's
    float crowd = 1.6F;           // how many columns a cloud has
    float taper = 0.4F;           // how much a column narrows
    float ball_min = 55.0F;       // radius of the smallest lobes
    float skirt = 110.0F;         // how much wider a large growing cloud is at its base
    float clump = 0.6F;           // how much clouds gather
    float gap = 1.0F;             // least distance between two over the sum of their radii
    float carpet = 0.0F;          // length of one wide closed area in each copy (m), 0: none
    float joined = 0.0F;          // share of large clouds that others grow into
    int fair = 0;                 // single fair-weather clouds in the gaps of each copy, at most
    float decaying = 0.2F;        // share of small clouds that dissolve
    float towering = 1.0F;        // share of the largest that grow into towers
    float pressed = 1.0F;         // share of the largest that spread a foot around their base
    float lift = 0.0F;            // how much higher the highest bases are than the lowest (m)
    float torn = 0.0F;            // how far the air bends the heaps and cuts into them (m)
    float absent = 0.35F;         // share left out of each copy but the first
    std::uint32_t seed = 1;
    Weather weather{};  // of kWeather
};

// Separate fair-weather heaps with blue gaps.
inline constexpr FieldStyle kSmallCumulus{.name = "small",
                                          .coverage = 0.255,
                                          .thickness = 2700.0F,
                                          .cover = 0.46F,
                                          .radius_min = 380.0F,
                                          .radius_max = 3100.0F,
                                          .size_power = 2.2F,
                                          .aspect = 1.0F,
                                          .stretch = 1.9F,
                                          .crowd = 5.0F,
                                          .ball_min = 160.0F,
                                          .skirt = 60.0F,
                                          .clump = 0.5F,
                                          .gap = 1.1F,
                                          .carpet = 0.0F,
                                          .joined = 0.6F,
                                          .fair = 48,
                                          .decaying = 0.3F,
                                          .towering = 0.35F,
                                          .pressed = 0.4F,
                                          .lift = 380.0F,
                                          .torn = 110.0F,
                                          .absent = 0.15F,
                                          .seed = 28};
// Big cumulus up to 3 km tall over wide bases.
inline constexpr FieldStyle kTowers{.name = "towers",
                                    .coverage = 0.30,
                                    .thickness = 3200.0F,
                                    .cover = 0.45F,
                                    .radius_min = 400.0F,
                                    .radius_max = 2700.0F,
                                    .aspect = 1.25F,
                                    .turret = 0.36F,
                                    .crowd = 2.6F,
                                    .taper = 0.32F,
                                    .ball_min = 60.0F,
                                    .gap = 0.95F,
                                    .decaying = 0.15F,
                                    .absent = 0.25F};
// EXPERIMENT: the clouds of Cloud Lab (src/clouds_lab.hpp). Of this only the name and the heights
// count; the field it makes is not looked at.
inline constexpr FieldStyle kLab{.name = "lab",
                                 .coverage = 0.30,
                                 .thickness = 2400.0F,
                                 .cover = 0.1F,
                                 .spare_cover = 0.1F,
                                 .radius_min = 400.0F,
                                 .radius_max = 900.0F};
// Clouds that a short simulation of the air grows (clouds_weather.hpp). Of the rest only the name
// and the base count; the field it makes is not looked at.
inline constexpr FieldStyle kWeather{.name = "weather",
                                     .coverage = 0.30,
                                     .thickness = 2400.0F,
                                     .cover = 0.1F,
                                     .spare_cover = 0.1F,
                                     .radius_min = 400.0F,
                                     .radius_max = 900.0F};
// The same sky with all but its smallest clouds `size` times as large, and more of them: as wide
// and as tall, the heads on them as they are.
[[nodiscard]] FieldStyle sized(FieldStyle style, double size) noexcept;
// Null for a name that is none of them.
[[nodiscard]] const FieldStyle* find_field_style(std::string_view name) noexcept;

class CloudField {
public:
    explicit CloudField(const FieldStyle& style);

    [[nodiscard]] const FieldStyle& style() const noexcept { return style_; }

    // R8, VIPER_CLOUDS_SHAPE_SIZE texels a side and shape_layers() high, x fastest, height slowest:
    // VIPER_CLOUDS_SHAPE_SPAN_M outside the surface is 0, as far inside is 1. The heaps are not cut
    // off at the base here: the density does that (clouds_shape.h).
    [[nodiscard]] const std::vector<std::uint8_t>& shape() const noexcept { return shape_; }
    [[nodiscard]] std::uint32_t shape_layers() const noexcept { return layers_; }

    struct Map {
        // RGBA8, VIPER_CLOUDS_MAP_SIZE texels a side, east fastest:
        //   r  how far the surface is drawn in, in 2 VIPER_CLOUDS_SHAPE_SPAN_M: 1 leaves nothing
        //   g  1 growing .. 0 dissolving
        //   b  how near a growing one is: 1 well inside, 0.5 at its edge, 0 about 1 km beside it
        std::vector<std::uint8_t> clouds;
        // R8, VIPER_CLOUDS_LANE_SIZE cells a side, east fastest, then north, then the eight
        // directions, then VIPER_CLOUDS_LANE_LAYERS heights: from anywhere in the cell, how far any
        // way in that eighth of the compass is free of cloud above that height (cloud_eighth and
        // cloud_lane_height in clouds_shape.h). In VIPER_CLOUDS_LANE_REACH_M, never too long.
        std::vector<std::uint8_t> lanes;
    };
    // For a share of the sky with cloud overhead, 0 (none) to greatest_coverage().
    [[nodiscard]] Map map(double coverage) const;

    // With every cloud there is a place for.
    [[nodiscard]] double greatest_coverage() const noexcept { return greatest_; }

private:
    struct Ball {
        float x, y, z, r;     // z above the base
        std::uint32_t cloud;  // of clouds_
        float skirt;          // how much larger r is near the base
    };
    struct Cloud {
        float x, y, r, solid, skirt;
        // The first of the clouds that touch it, and those they touch: they come and go together,
        // or one left out would take a flat slice off its neighbour.
        std::uint32_t cluster;
        bool foot;   // it leans on a thin layer around its base
        float lift;  // of its base above the lowest (m)
        // The copy its cluster counts in, from the copy its own middle is in: a cluster may reach
        // over the edge of a copy, and has to come and go there too.
        int dx = 0;
        int dy = 0;
    };
    // Which cloud a map texel of one copy belongs to.
    struct Owner {
        float reach;  // how far that one's balls reach over the texel, seen from above (m)
        std::uint32_t cloud;
        std::int8_t dx, dy;  // whether its middle is in the next copy over (-1, 0, 1)
    };
    // One cluster in one copy of the shape.
    struct Place {
        std::uint32_t cluster;
        std::uint32_t copy;
        double covered;  // share of the sky, with all before it in places_
    };
    class Generator;

    void bake_shape(const std::vector<Ball>& balls);
    void complete_owners();
    // Those from `first_spare` on appear only when a larger coverage is asked for.
    void order_places(std::size_t first_spare);
    [[nodiscard]] std::vector<std::uint8_t> lanes(const std::vector<float>& drawn_in,
                                                  const std::vector<float>& near) const;

    FieldStyle style_;
    std::uint32_t layers_ = 0;
    std::vector<Cloud> clouds_;
    std::vector<std::uint8_t> shape_;
    // Per map texel of one copy: its owner, and the most of the distances above it (m), above the
    // base and above each height of the lanes.
    std::vector<Owner> owners_;
    std::vector<float> highest_;
    std::vector<Place> places_;  // in the order in which they appear as the coverage grows
    double greatest_ = 0.0;
};

// The detail noise: RG8, VIPER_CLOUDS_DETAIL_SIZE texels a side and tiling, x fastest, then its
// VIPER_CLOUDS_DETAIL_LEVELS - 1 smaller copies, one after the other. r billows, g wisps.
[[nodiscard]] std::vector<std::uint8_t> bake_detail();

}  // namespace viper::render::clouds
