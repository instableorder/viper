#include <viper/map/projection.hpp>

#include <algorithm>
#include <cmath>
#include <format>
#include <numbers>

namespace viper::map {

namespace {

constexpr double kRadians = std::numbers::pi / 180.0;
constexpr double kClosest = 6400.0;  // pixels per degree: 14 m each in Nevada
constexpr double kLeastRange = 4.0;  // how much closer one can go, however small the theatre

// The tiles of a level that touch the rectangle.
std::vector<Tile> tiles_between(int z, Point low, Point high) {
    const double span = tile_span(z);
    const auto index = [span](double degrees) {
        return static_cast<std::int64_t>(std::floor((degrees + 180.0) / span));
    };
    std::vector<Tile> tiles;
    for (std::int64_t y = index(low.y); y <= index(high.y); ++y) {
        for (std::int64_t x = index(low.x); x <= index(high.x); ++x) {
            tiles.push_back({z, x, y});
        }
    }
    return tiles;
}

std::string angle_text(double degrees, char positive, char negative) {
    const auto tenths = std::lround(std::abs(degrees) * 600.0);
    return std::format("{} {}\u00b0{:02}.{}'", degrees < 0.0 ? negative : positive, tenths / 600,
                       tenths % 600 / 10, tenths % 10);
}

}  // namespace

std::string position_text(const Position& p) {
    return angle_text(p.lat_deg, 'N', 'S') + "  " + angle_text(p.lon_deg, 'E', 'W');
}

Point project(Position p) noexcept {
    return {p.lon_deg, -std::log(std::tan((45.0 + p.lat_deg * 0.5) * kRadians)) / kRadians};
}

Position unproject(Point p) noexcept {
    return {2.0 * std::atan(std::exp(-p.y * kRadians)) / kRadians - 90.0, p.x};
}

double tile_span(int z) noexcept {
    return std::ldexp(360.0, -z);
}

Point tile_corner(const Tile& t) noexcept {
    const double span = tile_span(t.z);
    return {static_cast<double>(t.x) * span - 180.0, static_cast<double>(t.y) * span - 180.0};
}

std::vector<Tile> overview_tiles(const Box& box) {
    const Point low = project({box.north, box.west});
    const Point high = project({box.south, box.east});
    const double longer = std::max(high.x - low.x, high.y - low.y);
    // The box is one to two tiles long.
    const int z = static_cast<int>(std::floor(std::log2(360.0 / longer))) + 1;
    return tiles_between(z, low, high);
}

View::View(const Box& box)
    : low_(project({box.north, box.west})),
      high_(project({box.south, box.east})),
      centre_{(low_.x + high_.x) * 0.5, (low_.y + high_.y) * 0.5} {}

double View::whole_box_scale() const noexcept {
    return std::min(width_ / (high_.x - low_.x), height_ / (high_.y - low_.y));
}

void View::stay_inside() noexcept {
    const double farthest = whole_box_scale();
    scale_ = std::clamp(scale_, farthest, std::max(farthest * kLeastRange, kClosest));
    centre_.x = std::clamp(centre_.x, low_.x, high_.x);
    centre_.y = std::clamp(centre_.y, low_.y, high_.y);
}

void View::resize(double width, double height) {
    width_ = width;
    height_ = height;
    if (fitted_) {
        show_all_of(*fitted_);
    } else {
        stay_inside();
    }
}

void View::fit(const Box& part) {
    fitted_ = part;
    if (width_ > 0.0 && height_ > 0.0) {
        show_all_of(part);
    }
}

void View::show_all_of(const Box& part) noexcept {
    const Point low = project({part.north, part.west});
    const Point high = project({part.south, part.east});
    scale_ = std::min(width_ / (high.x - low.x), height_ / (high.y - low.y));
    // The middle of the picture along one side: as wished, but with no more than the box around it.
    const auto middle = [](double wished, double half, double first, double last) {
        return first + half <= last - half ? std::clamp(wished, first + half, last - half) : wished;
    };
    centre_ = {middle((low.x + high.x) * 0.5, width_ * 0.5 / scale_, low_.x, high_.x),
               middle((low.y + high.y) * 0.5, height_ * 0.5 / scale_, low_.y, high_.y)};
}

void View::pan(double right, double down) {
    fitted_.reset();
    centre_.x -= right / scale_;
    centre_.y -= down / scale_;
    stay_inside();
}

void View::zoom(double factor, Point about) {
    fitted_.reset();
    const double right = about.x - width_ * 0.5;
    const double down = about.y - height_ * 0.5;
    const Point fixed{centre_.x + right / scale_, centre_.y + down / scale_};
    scale_ *= factor;
    stay_inside();
    centre_ = {fixed.x - right / scale_, fixed.y - down / scale_};
    stay_inside();
}

Point View::pixel(Position p) const noexcept {
    const Point at = project(p);
    return {(at.x - centre_.x) * scale_ + width_ * 0.5,
            (at.y - centre_.y) * scale_ + height_ * 0.5};
}

Position View::position(Point pixel) const noexcept {
    return unproject({centre_.x + (pixel.x - width_ * 0.5) / scale_,
                      centre_.y + (pixel.y - height_ * 0.5) / scale_});
}

Point View::origin() const noexcept {
    return {centre_.x * scale_ - width_ * 0.5, centre_.y * scale_ - height_ * 0.5};
}

int View::tile_level() const noexcept {
    return static_cast<int>(std::lround(std::log2(scale_ * 360.0 / Tile::kPixels)));
}

std::vector<Tile> View::tiles() const {
    const double half_width = width_ * 0.5 / scale_;
    const double half_height = height_ * 0.5 / scale_;
    std::vector<Tile> tiles = tiles_between(
        tile_level(),
        {std::max(low_.x, centre_.x - half_width), std::max(low_.y, centre_.y - half_height)},
        {std::min(high_.x, centre_.x + half_width), std::min(high_.y, centre_.y + half_height)});
    const double half_tile = tile_span(tile_level()) * 0.5;
    std::ranges::stable_sort(tiles, {}, [&](const Tile& t) {
        const Point corner = tile_corner(t);
        return std::hypot(corner.x + half_tile - centre_.x, corner.y + half_tile - centre_.y);
    });
    return tiles;
}

}  // namespace viper::map
