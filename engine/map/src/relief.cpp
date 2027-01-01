#include "photos.hpp"

#include <viper/map/relief.hpp>
#include <viper/terrain/material.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <iterator>
#include <numbers>
#include <utility>

namespace viper::map {

namespace {

constexpr auto kSide = static_cast<std::size_t>(Tile::kPixels);
// Posts beyond the picture's edge on every side, and how far apart, in pixels, two posts are from
// the one between them to show the shape of whole ranges rather than of single ridges.
constexpr std::size_t kReach = 4;
constexpr std::size_t kGrid = kSide + 2 * kReach;

constexpr double kMetresPerDegree = 111'320.0;
constexpr double kLowest = 350.0, kHighest = 3050.0;  // metres: darkest and lightest

// Steeper than the ground is, or the hills would hardly show.
constexpr double kRidgesSteeper = 2.4, kRangesSteeper = 5.0;

struct Shade {
    double tone;
    Colour colour;
};
// Night, as the window around the map (data/ui/theme.rcss). The lightest stays darker than what is
// drawn on the map.
constexpr std::array<Shade, 7> kNight{{
    {0.00, {11.0, 14.0, 38.0}},
    {0.10, {17.0, 22.0, 54.0}},
    {0.22, {28.0, 33.0, 76.0}},
    {0.42, {55.0, 62.0, 126.0}},
    {0.66, {98.0, 107.0, 184.0}},
    {0.86, {130.0, 139.0, 212.0}},
    {1.00, {146.0, 155.0, 224.0}},
}};

Colour colour_of(double tone) {
    const double t = std::clamp(tone, kNight.front().tone, kNight.back().tone);
    const auto above = std::ranges::find_if(kNight.begin() + 1, kNight.end(),
                                            [t](const Shade& s) { return s.tone >= t; });
    const auto below = above - 1;
    const double part = (t - below->tone) / (above->tone - below->tone);
    Colour colour{};
    for (std::size_t c = 0; c < colour.size(); ++c) {
        colour[c] = std::lerp(below->colour[c], above->colour[c], part);
    }
    return colour;
}

// The thread reads tile after tile of the map, each from few height tiles.
constexpr std::size_t kHeightTiles = 64;

// The coarsest level of heights with at least a post for each pixel, or the coarsest there is.
int height_level(const terrain::Theatre& theatre, double degrees_per_pixel) {
    int coarsest = theatre.sim_level();
    for (const terrain::TileRect& r : theatre.height_rects()) {
        coarsest = std::min(coarsest, static_cast<int>(r.z));
    }
    const double level = std::ceil(std::log2(180.0 / terrain::kCells / degrees_per_pixel));
    return std::max(coarsest, static_cast<int>(level));
}

// How much more light than level ground gets ground that rises so much, metres per metre, to the
// east and south. The light comes from the north-west, 38 degrees up.
double extra_light(double east, double south) {
    constexpr double kAcross = 0.557, kDown = 0.616;
    return (kAcross * (east + south) + kDown) / std::sqrt(east * east + south * south + 1.0) -
           kDown;
}

// The same for a post in the grid, from its neighbours `reach` pixels away.
double extra_light(const double* post, std::size_t reach, double steeper, double metres_per_pixel) {
    const auto across = static_cast<std::ptrdiff_t>(reach);
    const auto down = static_cast<std::ptrdiff_t>(reach * kGrid);
    const double slope = steeper / (2.0 * static_cast<double>(reach) * metres_per_pixel);
    return extra_light((post[across] - post[-across]) * slope, (post[down] - post[-down]) * slope);
}

// The light on a pixel: of single ridges and of whole ranges.
double relief_light(double ridges, double ranges) {
    return 0.45 * ridges + 0.55 * ranges;
}

Colour night_colour(double height, double light) {
    const double up = std::clamp((height - kLowest) / (kHighest - kLowest), 0.0, 1.0);
    return colour_of(0.09 + 0.27 * std::pow(up, 1.2) + (light > 0.0 ? 1.25 : 0.40) * light);
}

// How much of the ground around a pixel is water, and how much forest or fields, 0 to 1.
struct Cover {
    double water = 0.0;
    double green = 0.0;
};

double smoothstep(double low, double high, double v) {
    const double t = std::clamp((v - low) / (high - low), 0.0, 1.0);
    return t * t * (3.0 - 2.0 * t);
}

Colour mix(const Colour& a, const Colour& b, double part) {
    return {std::lerp(a[0], b[0], part), std::lerp(a[1], b[1], part), std::lerp(a[2], b[2], part)};
}

Colour photo_colour(Colour photo, const Cover& cover, double light) {
    // Dry lakes look bluish in the photographs; blue is for water only.
    photo[1] = std::min(photo[1], photo[0] * 0.97);
    photo[2] = std::min(photo[2], photo[0] * 0.90);
    // A little richer and darker, so that a route on it stays the brightest.
    const double grey = (photo[0] + photo[1] + photo[2]) / 3.0;
    for (double& c : photo) {
        const double rich = (grey + (c - grey) * 1.18) / 255.0;
        c = 255.0 * std::pow(std::clamp((rich - 0.08) / 0.92, 0.0, 1.0), 1.18);
    }
    const Colour green{photo[0] * 0.62, photo[1] * 0.92, photo[2] * 0.62};
    photo = mix(photo, green, 0.75 * smoothstep(0.1, 0.7, cover.green));
    for (double& c : photo) {
        c *= 0.90 + (light > 0.0 ? 0.40 : 0.62) * light;
    }
    constexpr Colour kWater{22.0, 66.0, 104.0};
    return mix(photo, kWater, smoothstep(0.3, 0.7, cover.water));
}

terrain::Material material_at(const terrain::Theatre& theatre, int level, double lat, double lon) {
    for (int z = level; z >= 0; --z) {
        const double x = (lon + 180.0) / terrain::span_deg(z);
        const double y = (90.0 - lat) / terrain::span_deg(z);
        const terrain::TileKey key{static_cast<std::uint32_t>(z), static_cast<std::uint32_t>(x),
                                   static_cast<std::uint32_t>(y)};
        const terrain::HeightTile* const tile =
            theatre.has_height_tile(key) ? theatre.height_tile(key) : nullptr;
        if (tile != nullptr) {
            return tile->material_at(static_cast<int>((y - std::floor(y)) * terrain::kCells),
                                     static_cast<int>((x - std::floor(x)) * terrain::kCells));
        }
    }
    return terrain::Material::Unknown;
}

Cover cover_around(const std::vector<terrain::Material>& materials, std::size_t at) {
    using terrain::Material;
    Cover cover;
    for (const std::size_t row : {at - kGrid, at, at + kGrid}) {
        for (const std::size_t i : {row - 1, row, row + 1}) {
            const Material m = materials[i];
            cover.water += m == Material::Water ? 1.0 / 9.0 : 0.0;
            cover.green += m == Material::Trees || m == Material::Crop ? 1.0 / 9.0 : 0.0;
        }
    }
    return cover;
}

bool contains(const std::vector<Picture>& pictures, const Tile& tile) {
    return std::ranges::find(pictures, tile, &Picture::tile) != pictures.end();
}

Box box_of(const terrain::Theatre& theatre) noexcept {
    return {theatre.south(), theatre.north(), theatre.west(), theatre.east()};
}

// `photos`: null for the look of the night.
Picture paint(const terrain::Theatre& theatre, Photos* photos, const Tile& tile) {
    const double step = tile_span(tile.z) / Tile::kPixels;
    // Counted from the edge of the map, so that neighbours get the same posts.
    const auto along = [step](std::int64_t t, std::size_t i) {
        const std::int64_t n =
            t * Tile::kPixels + static_cast<std::int64_t>(i) - static_cast<std::int64_t>(kReach);
        return (static_cast<double>(n) + 0.5) * step - 180.0;
    };
    std::vector<double> lats(kGrid);
    std::vector<double> lons(kGrid);
    for (std::size_t i = 0; i < kGrid; ++i) {
        const Position p = unproject({along(tile.x, i), along(tile.y, i)});
        lats[i] = p.lat_deg;
        lons[i] = p.lon_deg;
    }
    std::vector<double> heights(kGrid * kGrid);
    const int level = height_level(theatre, step);
    terrain::BaseSurface{theatre}.grid(lats, lons, level, heights);
    std::vector<terrain::Material> materials;
    if (photos != nullptr) {
        materials.reserve(kGrid * kGrid);
        for (const double lat : lats) {
            for (const double lon : lons) {
                materials.push_back(material_at(theatre, level, lat, lon));
            }
        }
    }

    const Box box = box_of(theatre);
    Picture picture{tile, std::vector<std::uint8_t>(kSide * kSide * 4)};
    for (std::size_t row = 0; row < kSide; ++row) {
        const double lat = lats[row + kReach];
        const double metres = step * kMetresPerDegree * std::cos(lat * std::numbers::pi / 180.0);
        const bool row_inside = lat >= box.south && lat <= box.north;
        for (std::size_t col = 0; col < kSide; ++col) {
            const double lon = lons[col + kReach];
            const std::size_t at = (row + kReach) * kGrid + col + kReach;
            const double* const post = &heights[at];
            const double ridges = extra_light(post, 1, kRidgesSteeper, metres);
            const double ranges = extra_light(post, kReach, kRangesSteeper, metres);
            const bool inside = row_inside && lon >= box.west && lon <= box.east;
            if (!inside || !std::isfinite(*post + ridges)) {
                continue;
            }
            const double light = relief_light(ridges, std::isfinite(ranges) ? ranges : ridges);
            const std::optional<Colour> photo =
                photos != nullptr ? photos->at(lat, lon, step) : std::nullopt;
            const Colour colour = photo ? photo_colour(*photo, cover_around(materials, at), light)
                                        : night_colour(*post, light);
            std::uint8_t* const pixel = &picture.rgba[(row * kSide + col) * 4];
            for (std::size_t c = 0; c < colour.size(); ++c) {
                pixel[c] = static_cast<std::uint8_t>(std::lround(colour[c]));
            }
            pixel[3] = 255;
        }
    }
    return picture;
}

}  // namespace

std::unique_ptr<Relief> Relief::open(const std::filesystem::path& theatre, Look look,
                                     std::string& error) {
    auto opened = std::make_unique<terrain::Theatre>();
    if (!opened->open(theatre, error)) {
        return nullptr;
    }
    opened->set_cache_capacity(kHeightTiles);
    if (opened->image_rects().empty()) {
        look = Look::Night;
    }
    return std::unique_ptr<Relief>(new Relief{std::move(opened), look});
}

Relief::Relief(std::unique_ptr<terrain::Theatre> theatre, Look look)
    : theatre_(std::move(theatre)),
      look_(look),
      box_(box_of(*theatre_)),
      runways_(theatre_->runways()) {
    thread_ = std::thread{[this] { run(); }};
}

Relief::~Relief() {
    {
        const std::scoped_lock lock{mutex_};
        stop_ = true;
    }
    changed_.notify_all();
    thread_.join();
}

void Relief::request(std::vector<Tile> tiles) {
    {
        const std::scoped_lock lock{mutex_};
        std::erase_if(tiles,
                      [this](const Tile& t) { return painting_ == t || contains(ready_, t); });
        std::ranges::reverse(tiles);
        wanted_ = std::move(tiles);
    }
    changed_.notify_all();
}

std::vector<Picture> Relief::take(std::size_t most) {
    const std::scoped_lock lock{mutex_};
    const auto end = ready_.begin() + static_cast<std::ptrdiff_t>(std::min(most, ready_.size()));
    std::vector<Picture> taken{std::make_move_iterator(ready_.begin()),
                               std::make_move_iterator(end)};
    ready_.erase(ready_.begin(), end);
    return taken;
}

void Relief::wait() {
    std::unique_lock lock{mutex_};
    changed_.wait(lock, [this] { return wanted_.empty() && !painting_; });
}

void Relief::run() {
    Photos photos{*theatre_};
    Photos* const used = look_ == Look::Photos ? &photos : nullptr;
    std::unique_lock lock{mutex_};
    while (true) {
        changed_.wait(lock, [this] { return stop_ || !wanted_.empty(); });
        if (stop_) {
            return;
        }
        painting_ = wanted_.back();
        wanted_.pop_back();
        lock.unlock();
        Picture picture = paint(*theatre_, used, *painting_);
        lock.lock();
        ready_.push_back(std::move(picture));
        painting_.reset();
        changed_.notify_all();
    }
}

}  // namespace viper::map
