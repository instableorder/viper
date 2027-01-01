// The map's projection and its relief, over the committed test theatre.
#include "test_harness.hpp"

#include <viper/map/projection.hpp>
#include <viper/map/relief.hpp>

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <memory>
#include <string>
#include <vector>

namespace map = viper::map;

namespace {

constexpr map::Box kNevada{35.5, 38.0, -117.5, -114.5};

const std::filesystem::path kTheatre =
    std::filesystem::path{VIPER_DATA_DIR} / "terrain" / "nellis-test";

bool near(map::Position a, map::Position b) {
    return std::hypot(a.lat_deg - b.lat_deg, a.lon_deg - b.lon_deg) < 1e-9;
}

int channel(const map::Picture& p, int row, int col, std::size_t c) {
    const std::size_t pixel =
        static_cast<std::size_t>(row) * map::Tile::kPixels + static_cast<std::size_t>(col);
    return p.rgba[pixel * 4 + c];
}

int alpha(const map::Picture& p, int row, int col) {
    return channel(p, row, col, 3);
}

int red(const map::Picture& p, int row, int col) {
    return channel(p, row, col, 0);
}

// A tile in the middle of the test theatre.
map::Tile middle_tile(int z) {
    const map::Point p = map::project({36.236, -115.035});
    const double span = map::tile_span(z);
    return {z, static_cast<std::int64_t>((p.x + 180.0) / span),
            static_cast<std::int64_t>((p.y + 180.0) / span)};
}

}  // namespace

VIPER_TEST("map: the projection goes there and back, with north up") {
    for (const map::Position p :
         {map::Position{36.2, -115.0}, map::Position{-41.0, 12.5}, map::Position{0.0, 0.0}}) {
        CHECK(near(map::unproject(map::project(p)), p));
    }
    CHECK(map::project({37.0, -115.0}).y < map::project({36.0, -115.0}).y);
    // Conformal: a small step north is as long as one east over the same ground.
    const map::Point at = map::project({36.0, -115.0});
    const double north = at.y - map::project({36.001, -115.0}).y;
    const double east = map::project({36.0, -114.999}).x - at.x;
    CHECK(std::abs(north * std::cos(36.0 * 3.14159265358979 / 180.0) / east - 1.0) < 1e-4);
}

VIPER_TEST("map: a view begins with the whole box and never shows less than it can") {
    map::View view{kNevada};
    view.resize(1920.0, 1080.0);
    const map::Point north_west = view.pixel({kNevada.north, kNevada.west});
    const map::Point south_east = view.pixel({kNevada.south, kNevada.east});
    CHECK(std::abs(north_west.y) < 1e-6);
    CHECK(std::abs(south_east.y - 1080.0) < 1e-6);
    CHECK(north_west.x > 0.0);
    CHECK(south_east.x < 1920.0);
    const double whole = view.pixels_per_degree();
    view.zoom(0.5, {0.0, 0.0});
    CHECK(view.pixels_per_degree() == whole);
    view.zoom(1e6, {960.0, 540.0});
    CHECK(view.pixels_per_degree() == 6400.0);
}

VIPER_TEST("map: a zoom keeps what is under the mouse, a pan takes it along") {
    map::View view{kNevada};
    view.resize(1920.0, 1080.0);
    const map::Point mouse{900.0, 300.0};
    const map::Position place = view.position(mouse);
    view.zoom(3.0, mouse);
    CHECK(near(view.position(mouse), place));
    view.pan(100.0, -40.0);
    CHECK(near(view.position({mouse.x + 100.0, mouse.y - 40.0}), place));
    // The middle stays in the box.
    view.pan(1e6, 1e6);
    CHECK(near(view.position({960.0, 540.0}), {kNevada.north, kNevada.west}));
}

VIPER_TEST("map: the tiles of a view cover it") {
    map::View view{kNevada};
    view.resize(1920.0, 1080.0);
    view.zoom(7.0, {960.0, 540.0});
    const std::vector<map::Tile> tiles = view.tiles();
    for (const map::Point corner : {map::Point{1.0, 1.0}, map::Point{1919.0, 1.0},
                                    map::Point{1.0, 1079.0}, map::Point{1919.0, 1079.0}}) {
        const map::Point at = map::project(view.position(corner));
        CHECK(std::ranges::count_if(tiles, [&](const map::Tile& t) {
                  const map::Point low = map::tile_corner(t);
                  const double span = map::tile_span(t.z);
                  return at.x >= low.x && at.x < low.x + span && at.y >= low.y &&
                         at.y < low.y + span;
              }) == 1);
    }
    CHECK(tiles.size() < 40);
    CHECK(map::overview_tiles(kNevada).size() <= 9);
    CHECK((map::Tile{4, 5, 7}.parent() == map::Tile{3, 2, 3}));
}

VIPER_TEST("map: relief is painted inside of the theatre only, and fits at the edges") {
    viper::terrain::Theatre theatre;
    std::string error;
    CHECK(theatre.open(kTheatre, error));

    // Far closer than the box is wide: all ground.
    const map::Tile tile = middle_tile(17);
    const map::Picture left = map::paint(theatre, tile);
    const map::Picture right = map::paint(theatre, {tile.z, tile.x + 1, tile.y});
    constexpr int kLast = map::Tile::kPixels - 1;
    int most_inside = 0;
    int most_between = 0;
    for (int row = 0; row <= kLast; ++row) {
        CHECK(alpha(left, row, 0) == 255);
        most_inside =
            std::max(most_inside, std::abs(red(left, row, kLast) - red(left, row, kLast - 1)));
        most_between = std::max(most_between, std::abs(red(right, row, 0) - red(left, row, kLast)));
    }
    CHECK(most_between <= most_inside + 2);

    // The box is a small part of this one.
    const map::Picture around = map::paint(theatre, middle_tile(10));
    const auto painted = std::ranges::count_if(
        around.rgba, [n = 0](std::uint8_t v) mutable { return n++ % 4 == 3 && v == 255; });
    const map::Box box = map::box_of(theatre);
    const map::Point low = map::project({box.north, box.west});
    const map::Point high = map::project({box.south, box.east});
    const double pixel = map::tile_span(10) / map::Tile::kPixels;
    const double expected = (high.x - low.x) * (high.y - low.y) / (pixel * pixel);
    CHECK(painted > 0);
    CHECK(static_cast<double>(painted) < expected * 1.2);
}

VIPER_TEST("map: tiles are painted in the background, once each") {
    std::string error;
    CHECK(map::Relief::open(kTheatre / "nowhere", error) == nullptr);
    CHECK(!error.empty());

    const std::unique_ptr<map::Relief> relief = map::Relief::open(kTheatre, error);
    CHECK(relief != nullptr);
    CHECK(relief->runways().size() == 2);
    const map::Tile a = middle_tile(15);
    const map::Tile b = a.parent();
    relief->request({a, b});
    relief->wait();
    relief->request({a, b});  // both are ready
    relief->wait();
    const std::vector<map::Picture> first = relief->take(1);
    CHECK(first.size() == 1);
    CHECK(first.front().tile == a);
    const std::vector<map::Picture> rest = relief->take(10);
    CHECK(rest.size() == 1);
    CHECK(rest.front().tile == b);

    // A new request replaces the last one; what is left of it does not hold up the end.
    std::vector<map::Tile> many;
    many.reserve(200);
    for (std::int64_t x = 0; x < 200; ++x) {
        many.push_back({17, x, 0});
    }
    relief->request(many);
    relief->request({a});
    relief->wait();
    CHECK(relief->take(300).size() <= 2);
    relief->request(many);
}
