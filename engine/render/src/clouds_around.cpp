#include "clouds_around.hpp"

#include "shader_types.hpp"

#include <viper/core/log.hpp>

#include <algorithm>
#include <clouds_boxes.h>
#include <cmath>
#include <cstring>
#include <span>
#include <utility>

namespace viper::render {

namespace {

constexpr VkImageLayout kGeneral = CloudsKit::kGeneral;
constexpr VkImageLayout kRead = CloudsKit::kRead;

// One minus the cosine of the way the sun has gone: after a tenth of a degree, some 24 s, the light
// is made again, after three at once.
constexpr double kSunJump = 1.5e-6;
constexpr double kSunFar = 1.4e-3;

// So much drier than for the last of them it is where there are no flat banks (g/kg).
constexpr float kNoBanks = 0.4F;

// One minus the cosine of the angle between two unit vectors, without its rounding.
double apart(const sim::Vec3& a, const sim::Vec3& b) {
    const sim::Vec3 d = a - b;
    return 0.5 * sim::dot(d, d);
}

constexpr int kWetSize = 2048;  // two texels to the narrowest of its noise

// Of clouds_weather_thrown.comp.
constexpr int kEven = -2;
constexpr int kLayered = -3;
constexpr int kWider = -4;
constexpr int kLeap = -5;  // and the next three down

std::array<std::uint32_t, 3> groups(const std::array<int, 2>& size, int layers, int each = 1) {
    return {
        CloudsKit::groups(static_cast<std::uint32_t>(size[0])),
        CloudsKit::groups(static_cast<std::uint32_t>(size[1])),
        CloudsKit::groups(static_cast<std::uint32_t>(layers), static_cast<std::uint32_t>(each))};
}

// Light that goes every way, turn by turn (pc.axis of clouds_weather_thrown.comp). A box begins
// with what the next wider one holds. One turn at random gets far, but takes ten times as long as
// an even one and would hold up a frame: a strip, in flight, does without.
constexpr std::array kWidestTurns{kLayered,  0,         1,         2,     kLeap,
                                  kLeap - 1, kLeap - 2, kLeap - 3, kLeap, kLeap - 1,
                                  kLeap - 2, kLeap - 3, kEven,     kEven};
constexpr std::array kTurns{kWider, 0,         kLeap,     kLeap - 1, kLeap - 2, kLeap - 3,
                            kLeap,  kLeap - 1, kLeap - 2, kLeap - 3, kEven,     kEven};
constexpr std::array kStripTurns{kWider,    kLeap,     kLeap - 1, kLeap - 2, kLeap - 3, kLeap,
                                 kLeap - 1, kLeap - 2, kLeap - 3, kEven,     kEven};
std::span<const int> turns(int box) {
    return box == VIPER_BOXES - 1 ? std::span<const int>{kWidestTurns}
                                  : std::span<const int>{kTurns};
}

// The place of a cell in a list row by row.
std::size_t cell_of(int x, int y, int across) {
    return static_cast<std::size_t>(y) * static_cast<std::size_t>(across) +
           static_cast<std::size_t>(x);
}

// How wide a tile of a box is (m), and after how many of them everything repeats.
constexpr int kTilesAcross = 16;
float tile_m(int box) {
    return gpu::box_wide(box) / static_cast<float>(kTilesAcross);
}
int tiles_around(int box) {
    return kTilesAcross << (VIPER_BOXES - 1 - box);
}
// The way from one tile to another, the shorter one round.
int tiles_from(int a, int b, int around) {
    const int way = ((b - a) % around + around) % around;
    return way > around / 2 ? way - around : way;
}

}  // namespace

CloudsAround::CloudsAround(RenderContext& ctx, const clouds::Weather& weather,
                           const std::vector<clouds::Place>& places, VkSampler across)
    : ctx_(ctx), weather_(weather), map_(places) {
    kit_ = std::make_unique<CloudsKit>(ctx_.gpu(), across, 16);
    CloudsKit& kit = *kit_;
    const auto [low, high] = all_cloudy();
    low_ = low;
    high_ = high;

    const auto volume = [&](VkFormat format, int size, int layers, const char* name) {
        return kit.image(CloudsKit::volume(format, size, layers), name);
    };
    field = volume(VK_FORMAT_R8G8_UNORM, VIPER_BOX_SIZE, VIPER_BOX_LAYERS, "clouds field");
    constexpr int kCells = VIPER_BOX_CLEAR_LAYERS * VIPER_BOXES;
    clear = volume(VK_FORMAT_R8_UNORM, VIPER_BOX_CLEAR_SIZE, kCells, "clouds clear air");
    occupied_ = volume(VK_FORMAT_R8_UNORM, VIPER_BOX_CLEAR_SIZE, kCells, "clouds occupied");
    for (Image& way : ways_) {
        way = volume(VK_FORMAT_R16_SFLOAT, VIPER_BOX_CLEAR_SIZE, kCells, "clouds ways");
    }
    sun =
        volume(VK_FORMAT_R16G16_SFLOAT, VIPER_BOX_LIGHT_SIZE, VIPER_BOX_LIGHT_LAYERS, "clouds sun");
    open = volume(VK_FORMAT_R16G16B16A16_SFLOAT, VIPER_BOX_LIGHT_SIZE, VIPER_BOX_LIGHT_LAYERS,
                  "clouds light");
    ImageDesc wet;
    wet.format = VK_FORMAT_R16G16_SFLOAT;
    wet.extent = {kWetSize, kWetSize, 1};
    wet.usage = VK_IMAGE_USAGE_SAMPLED_BIT | VK_IMAGE_USAGE_STORAGE_BIT;
    wet_ = kit.image(wet, "clouds wet places");
    stirred_ = stirred_air(across);
    places_ = kit.map(as_stored(places));
    noise = kit.small_eddies();
    veils = kit.veils(weather, veil_numbers);
    if (!kit.ok() || !stirred_ok_) {
        VIPER_LOG_ERROR("render", "clouds: the weather around the aircraft could not be made");
        return;
    }
    store_set_ = kit.set({{0, stirred_.view, kRead},
                          {4, wet_.view, kRead},
                          {5, places_.view, kRead},
                          {6, field.view},
                          {8, occupied_.view}});
    clear_sets_ = {kit.set({{0, occupied_.view}, {8, ways_[0].view}, {9, clear.view}}),
                   kit.set({{0, ways_[0].view}, {8, ways_[1].view}, {9, clear.view}}),
                   kit.set({{0, ways_[1].view}, {8, ways_[0].view}, {9, clear.view}})};
    sun_set_ = kit.set({{0, field.view, kRead}, {6, sun.view}});
    ground_set_ = kit.set({{0, field.view, kRead}});
    thrown_set_ = kit.set({{0, field.view, kRead},
                           {1, sun.view, kRead},
                           {2, clear.view, kRead},
                           {3, open.view},
                           {6, open.view}});
    const VkDescriptorSet wet_set = kit.set({{7, wet_.view}});
    ctx_.gpu().submit_now([&](VkCommandBuffer cmd) {
        transition(cmd, wet_, kGeneral, VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
                   VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT);
        kit.run(cmd, "clouds_boxes_wet.comp", wet_set, push_for({}),
                {kWetSize / 8, kWetSize / 8, 1});
        transition(cmd, wet_, kRead, VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
                   VK_ACCESS_2_SHADER_SAMPLED_READ_BIT);
    });
    ok_ = kit.ok();
    for (Buffer& b : staging_) {
        b = ctx_.gpu().create_buffer(CloudsKit::kMapBytes, VK_BUFFER_USAGE_TRANSFER_SRC_BIT, true,
                                     "clouds places");
        ok_ = ok_ && b.mapped != nullptr;
    }
}

CloudsAround::~CloudsAround() {
    kit_.reset();
    for (Buffer& b : staging_) {
        ctx_.gpu().destroy_later(b);
    }
    for (Image* i : {&field, &noise, &clear, &open, &sun, &veils, &places_, &wet_, &occupied_,
                     &ways_[0], &ways_[1], &stirred_}) {
        ctx_.gpu().destroy_later(*i);
    }
}

Image CloudsAround::stirred_air(VkSampler across) {
    // What makes it is needed only once.
    CloudsKit kit(ctx_.gpu(), across, 16);
    Gpu& g = ctx_.gpu();
    const std::vector<clouds::Eddies> sizes = clouds::eddy_sizes();
    constexpr std::size_t kColumns = std::size_t{VIPER_STIRRED_COLUMNS} * VIPER_STIRRED_COLUMNS;
    Buffer columns = g.create_buffer(kColumns * sizeof(float), VK_BUFFER_USAGE_STORAGE_BUFFER_BIT,
                                     true, "clouds columns");
    ImageDesc desc =
        CloudsKit::volume(VK_FORMAT_R16_SFLOAT, VIPER_STIRRED_SIZE, VIPER_STIRRED_LAYERS, 5);
    Image made = kit.image(desc, "clouds stirred air");
    gpu::WeatherPush push{};
    push.growth = clouds::kStirredGrowth;
    push.seed = static_cast<int>(weather_.seed) * 1000 + 57;
    Image before;
    for (std::size_t i = 0; kit.ok() && columns.mapped != nullptr && i < sizes.size(); ++i) {
        CloudsKit::Stirred now = kit.stir(sizes[i], static_cast<int>(i), before, push);
        g.destroy(before);
        if (kit.ok() && i + 1 == sizes.size()) {
            VkImageView top = g.create_view(made, VK_IMAGE_VIEW_TYPE_3D, 0, 1);
            const VkDescriptorSet looks =
                kit.set({{0, now.water.view}, {7, top}}, {{10, &now.air}, {11, &columns}});
            g.submit_now([&](VkCommandBuffer cmd) {
                transition(cmd, made, kGeneral, VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
                           VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT);

                kit.run(cmd, "clouds_boxes_stirred.comp", looks, push,
                        {VIPER_STIRRED_SIZE / 8, VIPER_STIRRED_SIZE / 8, VIPER_STIRRED_LAYERS / 8});
                CloudsKit::fill_mips(cmd, made);
                transition(cmd, made, kRead, VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
                           VK_ACCESS_2_SHADER_SAMPLED_READ_BIT);
            });
            g.destroy_later(top);
            std::vector<float> wettest(kColumns);
            std::memcpy(wettest.data(), columns.mapped, kColumns * sizeof(float));
            for (std::size_t s = 0; s < dry_.size(); ++s) {
                // With less to spare than that there is only a film of cloud, which nobody counts.
                constexpr float kFilm = 0.1F;
                dry_[s] = clouds::dryness(wettest, static_cast<float>(s) /
                                                       static_cast<float>(dry_.size() - 1)) -
                          kFilm;
            }
            VIPER_LOG_INFO(
                "render",
                "clouds: stirred air, dryness for 0.1 {:.2f}, 0.5 {:.2f}, 0.9 {:.2f} g/kg",
                dry_[dry_.size() / 10], dry_[dry_.size() / 2], dry_[dry_.size() * 9 / 10]);
        }
        before = std::exchange(now.water, {});
        kit.destroy(now);
    }
    g.destroy(before);
    g.destroy(columns);
    stirred_ok_ = kit.ok();
    return made;
}

std::vector<clouds::Place> CloudsAround::as_stored(std::vector<clouds::Place> places) const {
    for (clouds::Place& p : places) {
        // How dry the air has to be for so much of the sky to be cloud. Far above that there is
        // none.
        const float at = std::clamp(p.banks, 0.0F, 1.0F) * static_cast<float>(dry_.size() - 1);
        const auto i = std::min(static_cast<std::size_t>(at), dry_.size() - 2);
        const float dry = std::lerp(dry_[i], dry_[i + 1], at - static_cast<float>(i));
        p.banks = p.banks > VIPER_BOX_SHARE_LEAST ? dry : dry_[0] + kNoBanks;
    }
    return places;
}

std::optional<std::array<float, 2>> CloudsAround::cloudy_between(std::array<int, 2> from,
                                                                 std::array<int, 2> to) const {
    std::optional<std::array<float, 2>> range;
    for (int j = from[1]; j < to[1]; ++j) {
        for (int i = from[0]; i < to[0]; ++i) {
            const auto at = [&](int x, int y) {
                constexpr int kAll = clouds::kPlaces - 1;  // the map repeats
                return map_[cell_of(x & kAll, y & kAll, clouds::kPlaces)];
            };
            const std::array corners{at(i, j), at(i + 1, j), at(i, j + 1), at(i + 1, j + 1)};
            const auto here = clouds::cloudy(weather_, corners);
            if (here) {
                const std::array<float, 2> so_far = range.value_or(*here);
                range = {std::min(so_far[0], (*here)[0]), std::max(so_far[1], (*here)[1])};
            }
        }
    }
    return range;
}

std::array<float, 2> CloudsAround::all_cloudy() const {
    const auto [low, high] =
        cloudy_between({0, 0}, {clouds::kPlaces, clouds::kPlaces}).value_or(std::array{0.0F, 0.0F});
    const float top = std::min(high, VIPER_BOX_HIGH_M - VIPER_WEATHER_FIELD_FLOOR_M);
    return {std::clamp(low, 0.0F, top), top};
}

void CloudsAround::set_places(const std::vector<clouds::Place>& places) {
    // How much a place has changed: 1 is what one just sees. Heights only count where there is
    // cloud.
    const auto change = [](const clouds::Place& a, const clouds::Place& b) {
        const auto by = [&](float clouds::Place::* of, float seen) {
            return std::abs(a.*of - b.*of) / seen;
        };
        using clouds::Place;
        float all = by(&Place::heaps, 0.02F) + by(&Place::closed, 0.01F) +
                    by(&Place::banks, 0.02F) + by(&Place::mid_closed, 0.01F);
        if (std::max({a.heaps, a.closed, a.banks, b.heaps, b.closed, b.banks}) > 0.0F) {
            all += by(&Place::tall, 0.1F) + by(&Place::base, 25.0F) + by(&Place::deep, 25.0F);
        }
        if (std::max(a.mid_closed, b.mid_closed) > 0.0F) {
            all += by(&Place::mid_towers, 0.04F) + by(&Place::mid_base, 25.0F) +
                   by(&Place::mid_deep, 25.0F);
        }
        return all;
    };
    std::array<float, clouds::kPlaces> columns{};  // the most in each, from south to north
    for (std::size_t i = 0; i < places.size(); ++i) {
        float& most = columns[i % clouds::kPlaces];
        most = std::max(most, change(places[i], map_[i]));
    }
    map_ = places;
    new_map_ = true;
    // What was there before may still stand.
    const auto [low, high] = all_cloudy();
    if (high > low) {
        low_ = high_ > low_ ? std::min(low_, low) : low;
        high_ = std::max(high_, high);
    }
    constexpr float kPlace = VIPER_AROUND_M / static_cast<float>(clouds::kPlaces);
    for (int box = 0; box < VIPER_BOXES; ++box) {
        const auto b = static_cast<std::size_t>(box);
        for (int tile = 0; tile < kTiles; ++tile) {
            const int from = middle_[b][0] - kTiles / 2;
            const int there = from + ((tile - from) % kTiles + kTiles) % kTiles;
            const float at = static_cast<float>(there) * tile_m(box);
            const int first = static_cast<int>(std::floor(at / kPlace - 0.5F));
            const int last = static_cast<int>(std::floor((at + tile_m(box)) / kPlace - 0.5F)) + 1;
            float most = 0.0F;
            for (int i = first; i <= last; ++i) {
                most = std::max(most, columns[static_cast<std::size_t>(i & (clouds::kPlaces - 1))]);
            }
            float& stale = stale_[b][static_cast<std::size_t>(tile)];
            stale += most;
            const bool waits = std::any_of(strips_.begin(), strips_.end(), [&](const Strip& s) {
                return s.box == box && s.axis == 0 && s.tile == tile && s.done == 0;
            });
            if (stale >= 1.0F && !waits && made_) {
                stale = 0.0F;
                strips_.push_back(
                    {.box = box, .axis = 0, .tile = tile, .in_place = true, .pieces = {}});
            }
        }
    }
}

CloudsAround::Part CloudsAround::slab(int i) {
    int box = 0;
    int first = i * kSlab;
    while (first >= gpu::box_light_layers(box)) {
        first -= gpu::box_light_layers(box);
        ++box;
    }
    return {.box = box,
            .from = {0, 0},
            .size = {VIPER_BOX_LIGHT_SIZE, VIPER_BOX_LIGHT_SIZE},
            .first = first,
            .layers = kSlab};
}

std::array<int, 2> CloudsAround::cloudy_layers(int box, std::array<int, 2> tile) const {
    // All places of the map that lie in it, and one more on each side.
    const float place = VIPER_AROUND_M / static_cast<float>(clouds::kPlaces);
    std::array<std::array<int, 2>, 2> range{};
    for (std::size_t axis = 0; axis < 2; ++axis) {
        const int from = middle_[static_cast<std::size_t>(box)][axis] - kTiles / 2;
        const int there = from + ((tile[axis] - from) % kTiles + kTiles) % kTiles;
        const float at = static_cast<float>(there) * tile_m(box);
        range[axis] = {static_cast<int>(std::floor(at / place)) - 1,
                       static_cast<int>(std::floor((at + tile_m(box)) / place)) + 1};
    }
    const int layers = gpu::box_layers(box);
    const auto cloudy = cloudy_between({range[0][0], range[1][0]}, {range[0][1], range[1][1]});
    if (!cloudy) {
        return {layers, 0};
    }
    const auto [low, high] = *cloudy;
    // Whole groups of layers.
    const float each = VIPER_BOX_HIGH_M / static_cast<float>(layers) * kLayers;
    const auto group = [&](float up) { return (up + VIPER_WEATHER_FIELD_FLOOR_M) / each; };
    const int first = std::clamp(static_cast<int>(std::floor(group(low))) * kLayers, 0, layers);
    const int last = std::clamp(static_cast<int>(std::ceil(group(high))) * kLayers, first, layers);
    return {first, last};
}

std::vector<CloudsAround::Piece> CloudsAround::pieces_of(const Strip& strip) {
    std::vector<Piece> all;
    const int box = strip.box;
    const auto thin = static_cast<std::size_t>(strip.axis);
    const std::size_t length = 1 - thin;
    // A part `at_most` cells wide around the strip and as long as the box, of volumes with `size`
    // cells along a side.
    const auto part = [&](int size, int at_most, int first, int layers) {
        const int tile = size / kTiles;
        const int wide = std::min(at_most, size);
        Part p{.box = box, .from = {}, .size = {size, size}, .first = first, .layers = layers};
        p.from[thin] = strip.tile * tile - (wide - tile) / 2;
        p.size[thin] = wide;
        return p;
    };
    // In small pieces: in a dense field of cumulus one takes up to a ms. Only where there may be
    // cloud, or was.
    std::array<std::array<int, 2>, kTiles> cloudy{};
    int least = gpu::box_layers(box);
    int most = 0;
    for (int along = 0; along < kTiles; ++along) {
        std::array<int, 2> tile{};
        tile[thin] = strip.tile;
        tile[length] = along;
        std::array<int, 2>& had =
            had_[static_cast<std::size_t>(box)][cell_of(tile[0], tile[1], kTiles)];
        const std::array<int, 2> now = cloudy_layers(box, tile);
        std::array<int, 2>& both = cloudy[static_cast<std::size_t>(along)];
        both = {std::min(now[0], had[0]), std::max(now[1], had[1])};
        had = now;
        least = std::min(least, both[0]);
        most = std::max(most, both[1]);
    }
    for (int first = least; first < most; first += kLayers) {
        for (int along = 0; along < kTiles; ++along) {
            const std::array<int, 2>& layers = cloudy[static_cast<std::size_t>(along)];
            if (first >= layers[0] && first < layers[1]) {
                Part p = part(VIPER_BOX_SIZE, kTile, first, kLayers);
                p.from[length] = along * kTile;
                p.size[length] = kTile;
                all.push_back({Step::Field, 0, p});
            }
        }
    }
    // As far as a cell of the map of clear air looks.
    constexpr int kReach = 56;
    constexpr int kCells = VIPER_BOX_CLEAR_SIZE / kTiles + 2 * kReach;
    for (int axis = 0; axis < 2; ++axis) {
        constexpr int kEach = 8;
        for (int first = 0; first < VIPER_BOX_CLEAR_LAYERS; first += kEach) {
            all.push_back({Step::Clear, axis, part(VIPER_BOX_CLEAR_SIZE, kCells, first, kEach)});
        }
    }
    // Upwards all layers are needed at once: it goes by quarters of the strip instead.
    constexpr int kQuarter = VIPER_BOX_CLEAR_SIZE / 4;
    for (int from = 0; from < VIPER_BOX_CLEAR_SIZE; from += kQuarter) {
        Part p = part(VIPER_BOX_CLEAR_SIZE, kCells, 0, VIPER_BOX_CLEAR_LAYERS);
        p.from[length] = from;
        p.size[length] = kQuarter;
        all.push_back({Step::Clear, 2, p});
    }
    all.push_back(
        {Step::Ground, 0, part(VIPER_BOX_GROUND_SIZE, VIPER_BOX_GROUND_SIZE / kTiles, 0, 1)});
    // It also changes the light of the cells beside it.
    constexpr int kLit = 2 * VIPER_BOX_LIGHT_SIZE / kTiles;
    for (int first = 0; first < gpu::box_light_layers(box); first += kSlab) {
        all.push_back({Step::Sun, 0, part(VIPER_BOX_LIGHT_SIZE, kLit, first, kSlab)});
    }
    // In its place there is light already, better than that of the wider box.
    const std::span<const int> all_turns{kStripTurns};
    for (const int turn : strip.in_place ? all_turns.last(1) : all_turns) {
        if (turn == kWider) {
            // Beside the strip there is better than a guess.
            all.push_back({Step::Thrown, turn,
                           part(VIPER_BOX_LIGHT_SIZE, VIPER_BOX_LIGHT_SIZE / kTiles, 0,
                                gpu::box_light_layers(box))});
            continue;
        }
        constexpr int size = VIPER_BOX_LIGHT_SIZE / 2;
        for (int first = 0; first < gpu::box_light_layers(box); first += kSlab) {
            for (int from = 0; from < VIPER_BOX_LIGHT_SIZE; from += size) {
                Part p = part(VIPER_BOX_LIGHT_SIZE, kLit, first, kSlab);
                p.from[length] = from;
                p.size[length] = size;
                all.push_back({Step::Thrown, turn, p});
            }
        }
    }
    return all;
}

gpu::WeatherPush CloudsAround::push_for(const Part& part) const {
    gpu::WeatherPush push{};
    push.to_sun = {to_sun_.x, to_sun_.y, to_sun_.z, 0.0F};
    push.voxel = gpu::box_voxel(part.box);
    push.heaps = {weather_.heap, weather_.heap_tall};
    push.deck = {weather_.cell, weather_.roll_long, weather_.rolls,
                 0.45F * weather_.cells * std::min(weather_.depth, 700.0F)};
    push.depth = weather_.depth;
    push.seed = static_cast<int>(weather_.seed) * 1000;
    push.dry = dry_[0] + 0.99F * kNoBanks;
    push.box = part.box;
    const std::array<int, 2>& middle = middle_[static_cast<std::size_t>(part.box)];
    push.middle = {static_cast<float>(middle[0]) * tile_m(part.box),
                   static_cast<float>(middle[1]) * tile_m(part.box)};
    push.from_x = part.from[0];
    push.from_y = part.from[1];
    push.first = part.first;
    return push;
}

void CloudsAround::run(VkCommandBuffer cmd, const Piece& piece) {
    gpu::WeatherPush push = push_for(piece.part);
    push.axis = piece.axis;
    const auto run = [&](const char* shader, VkDescriptorSet set, int each = 1) {
        kit_->run(cmd, shader, set, push, groups(piece.part.size, piece.part.layers, each));
    };
    switch (piece.step) {
        case Step::Field: run("clouds_boxes_store.comp", store_set_, 8); break;
        case Step::Clear:
            run("clouds_boxes_clear.comp", clear_sets_[static_cast<std::size_t>(piece.axis)], 4);
            break;
        case Step::Ground: run("clouds_weather_sun.comp+GROUND", ground_set_); break;
        case Step::Sun: run("clouds_weather_sun.comp", sun_set_); break;
        case Step::Thrown: run("clouds_weather_thrown.comp", thrown_set_); break;
    }
}

void CloudsAround::add_pass(PrepareContext& ctx, Image& ground, std::vector<Piece> pieces) {
    if (pieces.empty()) {
        return;
    }
    if (ground_ != ground.image) {
        kit_->write(ground_set_, {{6, ground.view}});
        kit_->write(sun_set_, {{1, ground.view, kRead}});
        ground_ = ground.image;
    }
    // Each step reads what those before it have written.
    const Step step = pieces.front().step;
    std::vector<ImageUse> uses;
    switch (step) {
        case Step::Field:
            uses = {{&places_, Use::SampledCompute}, {&field, Use::StorageWrite}};
            break;
        case Step::Clear: uses = {{&clear, Use::StorageWrite}}; break;
        case Step::Ground:
            uses = {{&field, Use::SampledCompute}, {&ground, Use::StorageReadWrite}};
            break;
        case Step::Sun:
            uses = {{&field, Use::SampledCompute},
                    {&ground, Use::SampledCompute},
                    {&sun, Use::StorageWrite}};
            break;
        case Step::Thrown:
            uses = {{&field, Use::SampledCompute},
                    {&sun, Use::SampledCompute},
                    {&clear, Use::SampledCompute},
                    {&open, Use::StorageReadWrite}};
            break;
    }
    const bool made = step == Step::Field || step == Step::Clear;
    ctx.graph.add_pass(made ? "clouds made" : "clouds light", std::move(uses),
                       [this, pieces = std::move(pieces)](PassContext& c) {
                           for (const Piece& piece : pieces) {
                               run(c.cmd, piece);
                           }
                           // Or it goes on beside the next pass, and its time is taken for that
                           // one's.
                           memory_barrier(c.cmd, VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
                                          VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT,
                                          VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT,
                                          VK_ACCESS_2_MEMORY_READ_BIT);
                       });
}

bool CloudsAround::make_all(std::uint32_t slot) {
    Gpu& g = ctx_.gpu();
    constexpr VkPipelineStageFlags2 kCompute = VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT;
    g.submit_now([&](VkCommandBuffer cmd) {
        for (Image* i : {&field, &occupied_, &ways_[0], &ways_[1], &clear, &sun, &open}) {
            transition(cmd, *i, kGeneral, VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT,
                       VK_ACCESS_2_MEMORY_WRITE_BIT);
        }
        if (new_map_) {
            CloudsKit::map_texels(as_stored(map_), staging_[slot].mapped);
            transition(cmd, places_, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL,
                       VK_PIPELINE_STAGE_2_COPY_BIT, VK_ACCESS_2_TRANSFER_WRITE_BIT);
            CloudsKit::copy_map(cmd, staging_[slot], places_);
            new_map_ = false;
        }
        transition(cmd, places_, kRead, kCompute, VK_ACCESS_2_SHADER_SAMPLED_READ_BIT);
    });
    constexpr std::array<int, 2> kAll{VIPER_BOX_SIZE, VIPER_BOX_SIZE};
    constexpr std::array<int, 2> kCells{VIPER_BOX_CLEAR_SIZE, VIPER_BOX_CLEAR_SIZE};
    // In pieces: one long piece of work would hold up all else that is drawn.
    constexpr int kAtOnce = 40;
    for (int box = 0; box < VIPER_BOXES; ++box) {
        for (int first = 0; first < gpu::box_layers(box); first += kAtOnce) {
            const Part part{.box = box, .size = kAll, .first = first, .layers = kAtOnce};
            g.submit_now([&](VkCommandBuffer cmd) { run(cmd, {Step::Field, 0, part}); });
        }
        g.submit_now([&](VkCommandBuffer cmd) {
            for (int axis = 0; axis < 3; ++axis) {
                run(cmd, {Step::Clear,
                          axis,
                          {.box = box, .size = kCells, .layers = VIPER_BOX_CLEAR_LAYERS}});
            }
        });
    }
    g.submit_now([&](VkCommandBuffer cmd) {
        for (Image* i : {&field, &clear}) {
            transition(cmd, *i, kRead, VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT | kCompute,
                       VK_ACCESS_2_SHADER_SAMPLED_READ_BIT);
        }
    });
    for (int box = 0; box < VIPER_BOXES; ++box) {
        for (int y = 0; y < kTiles; ++y) {
            for (int x = 0; x < kTiles; ++x) {
                had_[static_cast<std::size_t>(box)][cell_of(x, y, kTiles)] =
                    cloudy_layers(box, {x, y});
            }
        }
    }
    strips_.clear();
    stale_ = {};
    const auto [low, high] = all_cloudy();
    low_ = low;
    high_ = high;
    return kit_->ok();
}

bool CloudsAround::follow(float2 eye) {
    // Not back and forth with an aircraft that circles over the edge of a tile.
    constexpr float kSlack = 0.6F;
    constexpr int kJump = 4;  // tiles
    const std::array<float, 2> at{eye.x, eye.y};
    std::array<std::array<int, 2>, VIPER_BOXES> to = middle_;
    for (int box = 0; box < VIPER_BOXES - 1; ++box) {  // the last holds all there is
        const auto b = static_cast<std::size_t>(box);
        for (std::size_t axis = 0; axis < 2; ++axis) {
            const float tile = at[axis] / tile_m(box);
            const auto nearest = static_cast<int>(std::lround(tile));
            const int way = tiles_from(middle_[b][axis], nearest, tiles_around(box));
            const float off = tile - static_cast<float>(nearest) + static_cast<float>(way);
            if (std::abs(off) <= kSlack) {
                continue;
            }
            if (std::abs(way) >= kJump) {
                return false;
            }
            to[b][axis] = nearest;
            for (int k = 1; k <= std::abs(way); ++k) {
                const int there =
                    middle_[b][axis] + (way > 0 ? k + kTiles / 2 - 1 : -k - kTiles / 2);
                Strip strip{.box = box,
                            .axis = static_cast<int>(axis),
                            .tile = (there % kTiles + kTiles) % kTiles,
                            .in_place = false,
                            .pieces = {}};
                std::erase_if(strips_, [&](const Strip& s) {
                    return s.box == strip.box && s.axis == strip.axis && s.tile == strip.tile;
                });
                strips_.push_back(std::move(strip));
            }
        }
    }
    middle_ = to;
    for (Strip& s : strips_) {
        if (s.pieces.empty() && !s.in_place) {
            s.pieces = pieces_of(s);
        }
    }
    return true;
}

bool CloudsAround::work(PrepareContext& ctx, Image& ground) {
    if (new_map_) {
        CloudsKit::map_texels(as_stored(map_), staging_[ctx.slot].mapped);
        ctx.graph.add_pass("clouds made", {{&places_, Use::TransferDst}},
                           [this, slot = ctx.slot](PassContext& c) {
                               CloudsKit::copy_map(c.cmd, staging_[slot], places_);
                           });
        new_map_ = false;
    }
    if (strips_.empty()) {
        return false;
    }
    int left = 0;
    std::array<int, VIPER_BOXES> behind{};
    for (const Strip& s : strips_) {
        if (!s.in_place) {
            left += static_cast<int>(s.pieces.size() - s.done);
            ++behind[static_cast<std::size_t>(s.box)];
        }
    }
    // As many pieces as it takes to be done within some seconds, or all at once if it goes too fast
    // for that. What stays in its place has time.
    constexpr int kFrames = 200;
    constexpr int kMostBehind = 4;
    const bool late =
        std::any_of(behind.begin(), behind.end(), [](int strips) { return strips > kMostBehind; });
    int now = late ? left : std::max((left + kFrames - 1) / kFrames, 1);
    bool on_ground = false;
    std::vector<Piece> pieces;
    // All clouds before any light on them, or that would be from what was there before; and the
    // finest box first, which is the first to be needed. In their place strips are done one after
    // the other.
    const auto lit = [](const Piece& p) { return p.step != Step::Field && p.step != Step::Clear; };
    const auto rank = [&](const Strip& s) {
        return s.in_place ? std::pair{2, s.done > 0 ? -1 : s.box}
                          : std::pair{lit(s.pieces[s.done]) ? 1 : 0, s.box};
    };
    const auto before = [&](const Strip& a, const Strip& b) { return rank(a) < rank(b); };
    while (now > 0 && !strips_.empty()) {
        const auto strip = std::min_element(strips_.begin(), strips_.end(), before);
        if (strip->pieces.empty()) {
            strip->pieces = pieces_of(*strip);
        }
        const bool light = lit(strip->pieces[strip->done]);
        for (; now > 0 && strip->done < strip->pieces.size(); ++strip->done, --now) {
            const Piece& next = strip->pieces[strip->done];
            if (lit(next) != light) {
                break;
            }
            if (!pieces.empty() && pieces.back().step != next.step) {
                add_pass(ctx, ground, std::exchange(pieces, {}));
            }
            on_ground = on_ground || next.step == Step::Ground;
            pieces.push_back(next);
        }
        if (strip->done == strip->pieces.size()) {
            strips_.erase(strip);
        }
    }
    add_pass(ctx, ground, std::move(pieces));
    return on_ground;
}

CloudsAround::Changed CloudsAround::prepare(PrepareContext& ctx, const Now& now, Image& ground) {
    if (!made_ || !follow(now.eye)) {
        for (int box = 0; box < VIPER_BOXES; ++box) {
            middle_[static_cast<std::size_t>(box)] = {
                static_cast<int>(std::lround(now.eye.x / tile_m(box))),
                static_cast<int>(std::lround(now.eye.y / tile_m(box)))};
        }
        made_ = make_all(ctx.slot);
        lit_ = false;
        VIPER_LOG_INFO("render",
                       "clouds: around {:.0f}, {:.0f} m, from {:.0f} to {:.0f} m over {:.0f} m",
                       now.eye.x, now.eye.y, low_, high_, weather_.base);
    }
    constexpr std::array<int, 2> kCells{VIPER_BOX_LIGHT_SIZE, VIPER_BOX_LIGHT_SIZE};
    constexpr std::array<int, 2> kGround{VIPER_BOX_GROUND_SIZE, VIPER_BOX_GROUND_SIZE};
    const double moved = lit_ ? apart(now.sun, lit_by_) : 1.0;
    if (moved > kSunFar) {
        to_sun_ = now.field_sun;
        std::vector<Piece> grounds;
        std::vector<Piece> suns;
        grounds.reserve(VIPER_BOXES);
        suns.reserve(kSlabs);
        for (int box = 0; box < VIPER_BOXES; ++box) {
            grounds.push_back({Step::Ground, 0, {.box = box, .size = kGround, .layers = 1}});
        }
        for (int i = 0; i < kSlabs; ++i) {
            suns.push_back({Step::Sun, 0, slab(i)});
        }
        add_pass(ctx, ground, std::move(grounds));
        add_pass(ctx, ground, std::move(suns));
        lit_ = true;
        lit_by_ = now.sun;
        next_part_ = 0;
        throws_.clear();
        for (int box = VIPER_BOXES - 1; box >= 0; --box) {
            for (const int turn : turns(box)) {
                const int layers = turn == kLayered ? 1 : gpu::box_light_layers(box);
                for (int first = 0; first < layers; first += kSlab) {
                    throws_.push_back({Step::Thrown,
                                       turn,
                                       {.box = box,
                                        .size = kCells,
                                        .first = first,
                                        .layers = std::min(layers, kSlab)}});
                }
            }
        }
        return {.ground = true, .all = true};
    }
    if (!throws_.empty()) {
        constexpr std::size_t kAtOnce = 16;
        const auto end =
            throws_.begin() + static_cast<std::ptrdiff_t>(std::min(kAtOnce, throws_.size()));
        add_pass(ctx, ground, {throws_.begin(), end});
        throws_.erase(throws_.begin(), end);
        return {.all = true};
    }
    const bool on_ground = work(ctx, ground);
    if (next_part_ == 0 && moved <= kSunJump) {
        return {.ground = on_ground};
    }
    // A part in each frame, or every such round would show as a jerk: first the way to the sun,
    // then the light that goes every way.
    const int part = next_part_;
    if (part == 0) {
        to_sun_ = now.field_sun;
        lit_by_ = now.sun;
    }
    next_part_ = (part + 1) % (kSlabs + kThrownParts);
    if (part < kSlabs) {
        const Part these = slab(part);
        if (these.first == 0) {
            add_pass(ctx, ground,
                     {{Step::Ground, 0, {.box = these.box, .size = kGround, .layers = 1}}});
        }
        add_pass(ctx, ground, {{Step::Sun, 0, these}});
        return {.ground = on_ground || part + 1 == kSlabs};
    }
    constexpr int kEach = VIPER_BOX_LIGHT_SIZE / kRows;
    Part rows = slab((part - kSlabs) / kEach);
    rows.from[1] = (part - kSlabs) % kEach * kRows;
    rows.size[1] = kRows;
    add_pass(ctx, ground, {{Step::Thrown, kEven, rows}});
    return {.ground = on_ground};
}

}  // namespace viper::render
