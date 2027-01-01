// The map's projection and its relief, over the committed test theatre.
#include "test_harness.hpp"

#include <viper/map/projection.hpp>
#include <viper/map/relief.hpp>
#include <viper/map/route_labels.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <memory>
#include <numbers>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#define STB_IMAGE_WRITE_IMPLEMENTATION
#define STB_IMAGE_WRITE_STATIC
#include <stb_image_write.h>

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

std::unique_ptr<map::Relief> open(const std::filesystem::path& theatre, map::Look look) {
    std::string error;
    std::unique_ptr<map::Relief> relief = map::Relief::open(theatre, look, error);
    CHECK(relief != nullptr);
    return relief;
}

map::Picture paint(map::Relief& relief, const map::Tile& tile) {
    relief.request({tile});
    relief.wait();
    std::vector<map::Picture> pictures = relief.take(1);
    CHECK(pictures.size() == 1);
    return std::move(pictures.front());
}

// The test theatre with one photograph of a single colour over all of it.
std::filesystem::path theatre_with_photo(std::array<std::uint8_t, 3> colour) {
    const std::filesystem::path copy =
        std::filesystem::temp_directory_path() / "viper-test-photo-theatre";
    std::filesystem::remove_all(copy);
    std::filesystem::copy(kTheatre, copy, std::filesystem::copy_options::recursive);
    constexpr int kSide = 256;
    std::vector<std::uint8_t> rgb;
    for (int i = 0; i < kSide * kSide; ++i) {
        rgb.insert(rgb.end(), colour.begin(), colour.end());
    }
    // Level 8: 0.7 degrees a tile.
    const std::filesystem::path column = copy / "image" / "8" / "92";
    std::filesystem::create_directories(column);
    CHECK(stbi_write_jpg((column / "76.jpg").string().c_str(), kSide, kSide, 3, rgb.data(), 95) !=
          0);
    std::ofstream{copy / "theatre.vtx", std::ios::app} << "image 8 92 76 92 76\n";
    return copy;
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

VIPER_TEST("map: a view fits a part, with nothing beyond the box where that can be helped") {
    const map::Box part{36.1, 37.3, -115.7, -114.8};
    map::View view{kNevada};
    view.fit(part);  // before there is a size
    view.resize(820.0, 540.0);
    const auto shows = [&view](const map::Box& box) {
        const map::Point north_west = view.pixel({box.north, box.west});
        const map::Point south_east = view.pixel({box.south, box.east});
        return north_west.x > -1e-6 && north_west.y > -1e-6 && south_east.x < 820.0 + 1e-6 &&
               south_east.y < 540.0 + 1e-6;
    };
    CHECK(shows(part));
    CHECK(std::abs(view.position({820.0, 270.0}).lon_deg - kNevada.east) < 1e-9);
    // Another size fits it again, until someone moves the map.
    view.resize(400.0, 300.0);
    view.resize(820.0, 540.0);
    CHECK(shows(part));
    view.pan(300.0, 0.0);
    view.resize(400.0, 300.0);
    view.resize(820.0, 540.0);
    CHECK(!shows(part));

    // Outside of a small theatre it is shown all the same.
    map::View small{{36.222, 36.25, -115.05, -115.02}};
    small.resize(820.0, 540.0);
    small.fit(part);
    const map::Point middle = small.pixel({36.7, -115.25});
    CHECK(std::abs(middle.x - 410.0) < 1.0);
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
    const std::unique_ptr<map::Relief> relief = open(kTheatre, map::Look::Night);

    // Far closer than the box is wide: all ground.
    const map::Tile tile = middle_tile(17);
    const map::Picture left = paint(*relief, tile);
    const map::Picture right = paint(*relief, {tile.z, tile.x + 1, tile.y});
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
    const map::Picture around = paint(*relief, middle_tile(10));
    const auto painted = std::ranges::count_if(
        around.rgba, [n = 0](std::uint8_t v) mutable { return n++ % 4 == 3 && v == 255; });
    const map::Box box = relief->box();
    const map::Point low = map::project({box.north, box.west});
    const map::Point high = map::project({box.south, box.east});
    const double pixel = map::tile_span(10) / map::Tile::kPixels;
    const double expected = (high.x - low.x) * (high.y - low.y) / (pixel * pixel);
    CHECK(painted > 0);
    CHECK(static_cast<double>(painted) < expected * 1.2);
}

VIPER_TEST("map: tiles are painted in the background, once each") {
    std::string error;
    CHECK(map::Relief::open(kTheatre / "nowhere", map::Look::Night, error) == nullptr);
    CHECK(!error.empty());

    const std::unique_ptr<map::Relief> relief = open(kTheatre, map::Look::Night);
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

VIPER_TEST("map: photographs show where a theatre has them") {
    const map::Tile tile = middle_tile(15);
    // Without any it has the look of the night.
    const std::unique_ptr<map::Relief> without = open(kTheatre, map::Look::Photos);
    CHECK(without->look() == map::Look::Night);
    const map::Picture night = paint(*without, tile);

    const std::filesystem::path theatre = theatre_with_photo({200, 120, 60});
    {
        const std::unique_ptr<map::Relief> with = open(theatre, map::Look::Photos);
        CHECK(with->look() == map::Look::Photos);
        const map::Picture photo = paint(*with, tile);
        const int middle = map::Tile::kPixels / 2;
        CHECK(alpha(photo, middle, middle) == 255);
        // The photograph is red, the night blue.
        CHECK(red(photo, middle, middle) > channel(photo, middle, middle, 2) + 50);
        CHECK(red(night, middle, middle) < channel(night, middle, middle, 2));

        // The map can be coarser than the coarsest photograph. The theatre is a few pixels there.
        const map::Picture coarse = paint(*with, middle_tile(7));
        int painted = 0;
        for (int row = 0; row < map::Tile::kPixels; ++row) {
            for (int col = 0; col < map::Tile::kPixels; ++col) {
                if (alpha(coarse, row, col) == 255) {
                    ++painted;
                    CHECK(red(coarse, row, col) > channel(coarse, row, col, 2) + 50);
                }
            }
        }
        CHECK(painted > 0);

        const std::unique_ptr<map::Relief> at_night = open(theatre, map::Look::Night);
        CHECK(paint(*at_night, tile).rgba == night.rgba);
    }
    std::filesystem::remove_all(theatre);
}

VIPER_TEST("map: the labels of a route are clear of its lines and of each other") {
    // The example route, and a narrow one that goes back on itself.
    const std::vector<std::vector<map::Point>> routes{
        {{729, 742},
         {1229, 580},
         {1262, 365},
         {1191, 162},
         {1010, 66},
         {785, 114},
         {570, 60},
         {370, 150},
         {417, 300},
         {260, 401},
         {408, 562},
         {680, 597},
         {1090, 817}},
        {{100, 500}, {500, 500}, {500, 440}, {120, 440}, {100, 300}, {600, 290}}};
    const auto corners = [](map::Point middle, map::Point size, double turn_deg) {
        const double turn = turn_deg * std::numbers::pi / 180.0;
        std::vector<map::Point> out;
        for (int x = -5; x <= 5; ++x) {
            for (const double y : {-0.5, 0.0, 0.5}) {
                const double across = size.x * x / 10.0;
                const double down = size.y * y;
                out.push_back({middle.x + across * std::cos(turn) - down * std::sin(turn),
                               middle.y + across * std::sin(turn) + down * std::cos(turn)});
            }
        }
        return out;
    };
    const auto to_line = [](map::Point p, map::Point a, map::Point b) {
        const double dx = b.x - a.x;
        const double dy = b.y - a.y;
        const double t =
            std::clamp(((p.x - a.x) * dx + (p.y - a.y) * dy) / (dx * dx + dy * dy), 0.0, 1.0);
        return std::hypot(a.x + dx * t - p.x, a.y + dy * t - p.y);
    };
    for (const std::vector<map::Point>& at : routes) {
        const std::vector<map::Point> number(at.size(), {38.0, 16.0});
        const std::vector<map::Point> course(at.size() - 1, {66.0, 16.0});
        const map::RouteLabels labels = map::place_route_labels(at, number, course, {}, 1.0);
        std::vector<std::vector<map::Point>> texts;
        for (const std::optional<map::Point>& p : labels.points) {
            CHECK(p.has_value());
            texts.push_back(corners(p.value_or(map::Point{}), number[0], 0.0));
        }
        for (const std::optional<map::Slanted>& leg : labels.legs) {
            if (leg) {
                CHECK(std::abs(leg->turn_deg) <= 90.0);
                texts.push_back(corners(leg->middle, course[0], leg->turn_deg));
            }
        }
        CHECK(texts.size() >= 2 * at.size() - 3);  // a leg or two may be too short
        for (std::size_t i = 0; i < texts.size(); ++i) {
            for (const map::Point p : texts[i]) {
                for (std::size_t k = 1; k < at.size(); ++k) {
                    CHECK(to_line(p, at[k - 1], at[k]) > 1.0);
                }
                for (std::size_t k = i + 1; k < texts.size(); ++k) {
                    for (const map::Point q : texts[k]) {
                        CHECK(std::hypot(p.x - q.x, p.y - q.y) > 1.0);
                    }
                }
            }
        }
    }
    CHECK(map::place_route_labels({}, {}, {}, {}, 1.0).points.empty());
}
