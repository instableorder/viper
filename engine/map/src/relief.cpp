#include <viper/map/relief.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <iterator>
#include <numbers>
#include <utility>

namespace viper::map {

namespace {

constexpr auto kSide = static_cast<std::size_t>(Tile::kPixels);
constexpr std::size_t kGrid = kSide + 2;  // a post for each pixel, and one more all around

constexpr double kMetresPerDegree = 111'320.0;
constexpr double kSteeper = 2.6;  // than the ground is, or the hills would hardly show
constexpr double kLowest = 500.0, kHighest = 2800.0;  // metres: darkest and lightest

using Colour = std::array<double, 3>;
constexpr Colour kLow{62.0, 61.0, 57.0}, kHigh{150.0, 144.0, 131.0};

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

// How bright ground is that rises so much, metres per metre, to the east and south. The light
// comes from the north-west.
double brightness(double east, double south) {
    const double light =
        (0.52 * (east + south) + 0.68) / std::sqrt(east * east + south * south + 1.0);
    return 0.36 + 0.94 * light;
}

bool contains(const std::vector<Picture>& pictures, const Tile& tile) {
    return std::ranges::find(pictures, tile, &Picture::tile) != pictures.end();
}

}  // namespace

Box box_of(const terrain::Theatre& theatre) noexcept {
    return {theatre.south(), theatre.north(), theatre.west(), theatre.east()};
}

Picture paint(const terrain::Theatre& theatre, const Tile& tile) {
    const double step = tile_span(tile.z) / Tile::kPixels;
    // Counted from the edge of the map, so that neighbours get the same posts.
    const auto along = [step](std::int64_t t, std::size_t i) {
        const std::int64_t n = t * Tile::kPixels + static_cast<std::int64_t>(i) - 1;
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
    terrain::BaseSurface{theatre}.grid(lats, lons, height_level(theatre, step), heights);

    const Box box = box_of(theatre);
    Picture picture{tile, std::vector<std::uint8_t>(kSide * kSide * 4)};
    for (std::size_t row = 1; row <= kSide; ++row) {
        const double metres =
            step * kMetresPerDegree * std::cos(lats[row] * std::numbers::pi / 180.0);
        const double slope = kSteeper / (2.0 * metres);
        const bool row_inside = lats[row] >= box.south && lats[row] <= box.north;
        for (std::size_t col = 1; col <= kSide; ++col) {
            const double* const post = &heights[row * kGrid + col];
            const double east = (post[1] - post[-1]) * slope;
            const double south = (post[kGrid] - *(post - kGrid)) * slope;
            const bool inside = row_inside && lons[col] >= box.west && lons[col] <= box.east;
            if (!inside || !std::isfinite(*post + east + south)) {
                continue;
            }
            const double up = std::clamp((*post - kLowest) / (kHighest - kLowest), 0.0, 1.0);
            const double bright = brightness(east, south);
            std::uint8_t* const pixel = &picture.rgba[((row - 1) * kSide + col - 1) * 4];
            for (std::size_t c = 0; c < kLow.size(); ++c) {
                const double colour = std::lerp(kLow[c], kHigh[c], up) * bright;
                pixel[c] = static_cast<std::uint8_t>(std::clamp(colour, 0.0, 255.0));
            }
            pixel[3] = 255;
        }
    }
    return picture;
}

std::unique_ptr<Relief> Relief::open(const std::filesystem::path& theatre, std::string& error) {
    auto opened = std::make_unique<terrain::Theatre>();
    if (!opened->open(theatre, error)) {
        return nullptr;
    }
    opened->set_cache_capacity(kHeightTiles);
    return std::unique_ptr<Relief>(new Relief{std::move(opened)});
}

Relief::Relief(std::unique_ptr<terrain::Theatre> theatre)
    : theatre_(std::move(theatre)), box_(box_of(*theatre_)), runways_(theatre_->runways()) {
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
    std::unique_lock lock{mutex_};
    while (true) {
        changed_.wait(lock, [this] { return stop_ || !wanted_.empty(); });
        if (stop_) {
            return;
        }
        painting_ = wanted_.back();
        wanted_.pop_back();
        lock.unlock();
        Picture picture = paint(*theatre_, *painting_);
        lock.lock();
        ready_.push_back(std::move(picture));
        painting_.reset();
        changed_.notify_all();
    }
}

}  // namespace viper::map
