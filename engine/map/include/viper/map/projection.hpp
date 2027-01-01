// The map's projection and what part of the map one sees.
#pragma once

#include <compare>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace viper::map {

struct Position {
    double lat_deg = 0.0;
    double lon_deg = 0.0;
};

// N 36°14.2'  W 115°02.1', as on the jet's displays.
[[nodiscard]] std::string position_text(const Position& p);

// On the map in degrees of longitude, to the east and south from 0 N 0 E; or in pixels, to the
// right and down.
struct Point {
    double x = 0.0;
    double y = 0.0;

    friend constexpr bool operator==(const Point&, const Point&) = default;
};

struct Box {
    double south = 0.0, north = 0.0, west = 0.0, east = 0.0;  // degrees
};

[[nodiscard]] Point project(Position p) noexcept;
[[nodiscard]] Position unproject(Point p) noexcept;

// A square of the map. Zoom level z has 2^z of them around the equator, x counts from 180 W and y
// from as far north as 180 degrees of longitude are wide.
struct Tile {
    static constexpr int kPixels = 512;  // per side

    int z = 0;
    std::int64_t x = 0;
    std::int64_t y = 0;

    friend constexpr auto operator<=>(const Tile&, const Tile&) = default;

    [[nodiscard]] Tile parent() const noexcept { return {z - 1, x >> 1, y >> 1}; }
};

// Degrees of longitude per side of a tile.
[[nodiscard]] double tile_span(int z) noexcept;
// Its north-western corner on the map, in degrees.
[[nodiscard]] Point tile_corner(const Tile& t) noexcept;

// A few tiles with the whole box on them.
[[nodiscard]] std::vector<Tile> overview_tiles(const Box& box);

class View {
public:
    // The whole box, in a picture of no size yet.
    explicit View(const Box& box);

    // Keeps the middle and the scale, or what fit() asked for. The first size shows the whole box.
    void resize(double width, double height);
    // Shows this part, as large as it fits, until the map is moved or zoomed. Around it nothing
    // beyond the view's own box shows, where that can be helped.
    void fit(const Box& part);
    // The map moves by so many pixels.
    void pan(double right, double down);
    // `factor` > 1: closer. What is at the pixel `about` stays there, as far as the box allows.
    void zoom(double factor, Point about);

    [[nodiscard]] double pixels_per_degree() const noexcept { return scale_; }
    [[nodiscard]] Point size() const noexcept { return {width_, height_}; }
    [[nodiscard]] Point pixel(Position p) const noexcept;
    [[nodiscard]] Position position(Point pixel) const noexcept;
    // The pixel at the upper left, counted from 0 N 0 E at this scale.
    [[nodiscard]] Point origin() const noexcept;

    // The zoom level whose pixels are nearest to the screen's.
    [[nodiscard]] int tile_level() const noexcept;
    // Those of that level that show some of the box, nearest to the middle first.
    [[nodiscard]] std::vector<Tile> tiles() const;

private:
    void stay_inside() noexcept;
    void show_all_of(const Box& part) noexcept;
    [[nodiscard]] double whole_box_scale() const noexcept;

    Point low_, high_;  // the box on the map, degrees
    Point centre_;
    double scale_ = 0.0;  // pixels per degree of longitude; 0: not sized yet
    double width_ = 0.0, height_ = 0.0;
    std::optional<Box> fitted_;
};

}  // namespace viper::map
