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
#include <vector>

using namespace viper::render::clouds;

namespace {

constexpr std::size_t kShape = VIPER_CLOUDS_SHAPE_SIZE;
constexpr std::size_t kMap = VIPER_CLOUDS_MAP_SIZE;
constexpr std::size_t kDetail = VIPER_CLOUDS_DETAIL_SIZE;

const CloudField& field() {
    static const CloudField f{kSmallCumulus};
    return f;
}

}  // namespace

VIPER_TEST("cloud field: the same clouds every time, others for another seed") {
    const CloudField again{kSmallCumulus};
    CHECK(again.shape() == field().shape());
    CHECK(again.map(kSmallCumulus.coverage) == field().map(kSmallCumulus.coverage));
    FieldStyle other = kSmallCumulus;
    other.seed = 2;
    CHECK(CloudField{other}.shape() != field().shape());
}

VIPER_TEST("cloud field: the shape repeats without a seam, is flat below and open above") {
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
    for (std::size_t z = 0; z < layers; ++z) {
        for (std::size_t i = 0; i < kShape; ++i) {
            for (const std::size_t j : {std::size_t{0}, std::size_t{100}}) {
                const std::size_t before = (j + kShape - 1) % kShape;
                steepest = std::max({steepest, std::abs(at(j, i, z) - at(before, i, z)),
                                     std::abs(at(i, j, z) - at(i, before, z))});
            }
            for (std::size_t j = 0; j < kShape; ++j) {
                cloudy += at(i, j, z) > 128 ? 1 : 0;
                highest = z + 1 == layers ? std::max(highest, at(i, j, z)) : highest;
            }
        }
    }
    CHECK(steepest <= kMost);
    CHECK(cloudy > 10000);
    // The first cell is 60 m under the base, the last above the layer.
    CHECK(*std::max_element(shape.begin(), shape.begin() + kShape * kShape) < 128 - 25);
    CHECK(highest < 128);
}

VIPER_TEST("cloud field: a larger coverage only adds clouds") {
    CHECK(field().greatest_coverage() > 0.15 && field().greatest_coverage() < 0.2);
    std::vector<std::uint8_t> last = field().map(0.0);
    std::size_t left = 0;
    for (std::size_t i = 0; i < last.size(); i += 4) {
        // Nothing anywhere, as far as the map can say.
        left += last[i] == 255 && last[i + 3] == 255 ? 0U : 1U;
    }
    CHECK(left == 0);
    double drawn_in = 0.0;
    for (const double coverage : {0.05, 0.1, 0.14, 1.0}) {
        const std::vector<std::uint8_t> map = field().map(coverage);
        CHECK(map.size() == kMap * kMap * 4);
        std::size_t less = 0;
        double cut = 0.0;
        for (std::size_t i = 0; i < map.size(); i += 4) {
            less += map[i] > last[i] ? 1U : 0U;
            cut += map[i];
        }
        CHECK(less == 0);
        CHECK(drawn_in == 0.0 || cut < drawn_in);
        drawn_in = cut;
        last = map;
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
        const std::vector<std::uint8_t> map = f.map(style->coverage);
        int sliced = 0;
        int cloudy = 0;
        for (std::size_t y = 0; y < kMap; ++y) {
            for (std::size_t x = 0; x + 1 < kMap; ++x) {
                const auto high = [&](std::size_t at) {
                    return highest[y % kCopy * kCopy + at % kCopy] > 128;
                };
                if (high(x) && high(x + 1)) {
                    const int here = map[(y * kMap + x) * 4];
                    const int next = map[(y * kMap + x + 1) * 4];
                    ++cloudy;
                    sliced += std::min(here, next) < 40 && std::abs(here - next) > 40 ? 1 : 0;
                }
            }
        }
        CHECK(cloudy > 10000);
        CHECK(sliced == 0);
    }
}

VIPER_TEST("cloud field: towers are the same machine with other numbers") {
    CHECK(find_field_style("small") == &kSmallCumulus && find_field_style("towers") == &kTowers);
    CHECK(find_field_style("") == nullptr);
    const CloudField towers{kTowers};
    CHECK(towers.shape_layers() == 85);
    CHECK(towers.greatest_coverage() > 0.4 && towers.greatest_coverage() < 0.5);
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
