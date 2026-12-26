// The cloud field's generator (clouds_field.hpp): what the volumes and the map promise the shaders.
#include "test_harness.hpp"

#include <viper/render/clouds_field.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <shared.h>
#include <utility>
#include <vector>

using namespace viper::render::clouds;

namespace {

constexpr std::size_t kShape = VIPER_CLOUDS_SHAPE_SIZE;
constexpr std::size_t kMap = VIPER_CLOUDS_MAP_SIZE;
constexpr std::size_t kLane = VIPER_CLOUDS_LANE_SIZE;
constexpr std::size_t kSlices = std::size_t{VIPER_CLOUDS_LANE_LAYERS} * VIPER_CLOUDS_LANE_EIGHTHS;
constexpr std::size_t kDetail = VIPER_CLOUDS_DETAIL_SIZE;

const CloudField& field() {
    static const CloudField f{kSmallCumulus};
    return f;
}

}  // namespace

VIPER_TEST("cloud field: the same clouds every time, others for another seed") {
    const CloudField again{kSmallCumulus};
    CHECK(again.shape() == field().shape());
    const CloudField::Map map = again.map(kSmallCumulus.coverage);
    CHECK(map.clouds == field().map(kSmallCumulus.coverage).clouds);
    CHECK(map.lanes == field().map(kSmallCumulus.coverage).lanes);
    FieldStyle other = kSmallCumulus;
    other.seed = 2;
    CHECK(CloudField{other}.shape() != field().shape());
}

VIPER_TEST("cloud field: the shape repeats without a seam, is wide below and open above") {
    const std::vector<std::uint8_t>& shape = field().shape();
    const std::size_t layers = field().shape_layers();
    CHECK(shape.size() == kShape * kShape * layers);
    const auto at = [&](std::size_t x, std::size_t y, std::size_t z) {
        return static_cast<int>(shape[(z * kShape + y) * kShape + x]);
    };
    // Distances change by no more than the way between two cells (40 m of 512 on 255 steps), over
    // the edge too.
    constexpr int kMost = 21;
    int steepest = 0;
    int highest = 0;
    int cloudy = 0;
    std::vector<int> wide(layers, 0);
    for (std::size_t z = 0; z < layers; ++z) {
        for (std::size_t i = 0; i < kShape; ++i) {
            for (const std::size_t j : {std::size_t{0}, std::size_t{100}}) {
                const std::size_t before = (j + kShape - 1) % kShape;
                steepest = std::max({steepest, std::abs(at(j, i, z) - at(before, i, z)),
                                     std::abs(at(i, j, z) - at(i, before, z))});
            }
            for (std::size_t j = 0; j < kShape; ++j) {
                cloudy += at(i, j, z) > 128 ? 1 : 0;
                wide[z] += at(i, j, z) > 128 ? 1 : 0;
                highest = z + 1 == layers ? std::max(highest, at(i, j, z)) : highest;
            }
        }
    }
    CHECK(steepest <= kMost);
    CHECK(cloudy > 10000);
    // 60 m over the base, where the skirts are, and 300 m, where they are not. The last cell is
    // above the layer.
    CHECK(wide[3] > 1.5 * wide[9]);
    CHECK(highest < 128);
}

VIPER_TEST("cloud field: fair-weather clouds stand alone in the gaps and leave the others be") {
    FieldStyle with = kSmallCumulus;
    with.spare_cover = 0.0F;
    FieldStyle without = with;
    without.fair = 0;
    const std::vector<std::uint8_t> before = CloudField{without}.shape();
    const std::vector<std::uint8_t> after = CloudField{with}.shape();
    CHECK(before.size() == after.size());
    int changed = 0;
    std::vector<std::uint8_t> gained(kShape * kShape, 0);
    for (std::size_t i = 0; i < before.size(); ++i) {
        // In a cloud and up to 100 m beside it nothing is different.
        changed += before[i] > 78 && before[i] != after[i] ? 1 : 0;
        if (before[i] <= 78 && after[i] > 128) {
            gained[i % (kShape * kShape)] = 1;
        }
    }
    CHECK(changed == 0);
    const auto more = static_cast<double>(std::count(gained.begin(), gained.end(), 1)) /
                      static_cast<double>(gained.size());
    CHECK(more > 0.03 && more < 0.10);
}

VIPER_TEST("cloud field: a larger coverage only adds clouds") {
    CHECK(field().greatest_coverage() > 0.2 && field().greatest_coverage() < 0.26);
    CloudField::Map last = field().map(0.0);
    std::size_t left = 0;
    for (std::size_t i = 0; i < last.clouds.size(); i += 4) {
        left += last.clouds[i] == 255 ? 0U : 1U;
    }
    CHECK(left == 0);
    // Nothing anywhere, as far as the lanes can say.
    CHECK(*std::min_element(last.lanes.begin(), last.lanes.end()) == 255);
    double drawn_in = 0.0;
    for (const double coverage : {0.05, 0.1, 0.14, 1.0}) {
        CloudField::Map map = field().map(coverage);
        CHECK(map.clouds.size() == kMap * kMap * 4);
        CHECK(map.lanes.size() == kLane * kLane * kSlices);
        std::size_t less = 0;
        double cut = 0.0;
        for (std::size_t i = 0; i < map.clouds.size(); i += 4) {
            less += map.clouds[i] > last.clouds[i] ? 1U : 0U;
            cut += map.clouds[i];
        }
        CHECK(less == 0);
        std::size_t longer = 0;
        for (std::size_t i = 0; i < map.lanes.size(); ++i) {
            longer += map.lanes[i] > last.lanes[i] ? 1U : 0U;
        }
        CHECK(longer == 0);
        CHECK(drawn_in == 0.0 || cut < drawn_in);
        drawn_in = cut;
        last = std::move(map);
    }
}

VIPER_TEST("cloud field: no cloud is sliced where a neighbour is left out") {
    // Two map texels side by side, both under a heap: if one keeps its cloud so does the other.
    constexpr std::size_t kCopy = kMap / 4;
    constexpr std::size_t kCells = kShape / kCopy;
    for (const FieldStyle* style : {&kSmallCumulus, &kTowers}) {
        const CloudField f{*style};
        std::vector<int> highest(kCopy * kCopy, 0);
        for (std::size_t i = 0; i < f.shape().size(); ++i) {
            const std::size_t x = i % kShape / kCells;
            const std::size_t y = i / kShape % kShape / kCells;
            highest[y * kCopy + x] =
                std::max(highest[y * kCopy + x], static_cast<int>(f.shape()[i]));
        }
        for (const double share : {0.4, 1.0, 1.4}) {
            const std::vector<std::uint8_t> map = f.map(share * style->coverage).clouds;
            int sliced = 0;
            int cloudy = 0;
            const auto high = [&](std::size_t x, std::size_t y) {
                return highest[y % kCopy * kCopy + x % kCopy] > 128;
            };
            const auto drawn_in = [&](std::size_t x, std::size_t y) {
                return static_cast<int>(map[(y % kMap * kMap + x % kMap) * 4]);
            };
            for (std::size_t i = 0; i < 2 * kMap * kMap; ++i) {
                const std::size_t x = i / 2 % kMap;
                const std::size_t y = i / 2 / kMap;
                // The next one east and the next one north, over the edges of the copies too.
                const std::size_t east = i % 2;
                if (high(x, y) && high(x + east, y + 1 - east)) {
                    const int here = drawn_in(x, y);
                    const int next = drawn_in(x + east, y + 1 - east);
                    ++cloudy;
                    sliced += std::min(here, next) < 40 && std::abs(here - next) > 40 ? 1 : 0;
                }
            }
            CHECK(cloudy > 10000);
            CHECK(sliced == 0);
        }
    }
}

VIPER_TEST("cloud field: towers are the same machine with other numbers") {
    CHECK(find_field_style("small") == &kSmallCumulus && find_field_style("towers") == &kTowers);
    CHECK(find_field_style("") == nullptr);
    const CloudField towers{kTowers};
    CHECK(towers.shape_layers() == 85);
    CHECK(towers.greatest_coverage() > 0.45 && towers.greatest_coverage() < 0.55);
    // Cloud up to near the top of the layer.
    const std::size_t high = kShape * kShape * 75;
    CHECK(*std::max_element(towers.shape().begin() + static_cast<std::ptrdiff_t>(high),
                            towers.shape().end()) > 128);
}

VIPER_TEST("cloud field: the detail tiles, and its copies keep the mean") {
    const std::vector<std::uint8_t> detail = bake_detail();
    CHECK(detail == bake_detail());
    const auto at = [&](std::size_t x, std::size_t y, std::size_t z, std::size_t c) {
        return static_cast<double>(detail[((z * kDetail + y) * kDetail + x) * 2 + c]);
    };
    for (std::size_t c = 0; c < 2; ++c) {
        double seam = 0.0;
        double inner = 0.0;
        for (std::size_t i = 0; i < kDetail; ++i) {
            for (std::size_t j = 0; j < kDetail; ++j) {
                seam += std::abs(at(0, i, j, c) - at(kDetail - 1, i, j, c)) +
                        std::abs(at(i, 0, j, c) - at(i, kDetail - 1, j, c)) +
                        std::abs(at(i, j, 0, c) - at(i, j, kDetail - 1, c));
                inner += std::abs(at(63, i, j, c) - at(64, i, j, c)) +
                         std::abs(at(i, 63, j, c) - at(i, 64, j, c)) +
                         std::abs(at(i, j, 63, c) - at(i, j, 64, c));
            }
        }
        CHECK(seam < 1.5 * inner);
    }
    std::size_t from = 0;
    std::array<double, 2> first{};
    for (std::size_t level = 0; level < VIPER_CLOUDS_DETAIL_LEVELS; ++level) {
        const std::size_t size = kDetail >> level;
        const std::size_t cells = size * size * size;
        for (std::size_t c = 0; c < 2; ++c) {
            double sum = 0.0;
            for (std::size_t i = 0; i < cells; ++i) {
                sum += detail[from + i * 2 + c];
            }
            const double mean = sum / static_cast<double>(cells) / 255.0;
            first[c] = level == 0 ? mean : first[c];
            CHECK(std::abs(mean - first[c]) < 0.005);
        }
        from += cells * 2;
    }
    CHECK(from == detail.size());
}
