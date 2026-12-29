#include "clouds_around.hpp"

#include "shader_types.hpp"

#include <viper/core/log.hpp>

#include <algorithm>
#include <clouds_boxes.h>
#include <utility>

namespace viper::render {

namespace {

constexpr VkImageLayout kGeneral = CloudsKit::kGeneral;
constexpr VkImageLayout kRead = CloudsKit::kRead;

// One minus the cosine of the way the sun has gone: after a tenth of a degree, some 24 s, the light
// is made again, after three at once.
constexpr double kSunJump = 1.5e-6;
constexpr double kSunFar = 1.4e-3;

constexpr int kWetSize = 2048;  // two texels to the narrowest of its noise

// Of clouds_weather_thrown.comp.
constexpr int kEven = -2;
constexpr int kLayered = -3;

std::array<std::uint32_t, 3> groups(const std::array<int, 2>& size, int layers, int each = 1) {
    return {
        CloudsKit::groups(static_cast<std::uint32_t>(size[0])),
        CloudsKit::groups(static_cast<std::uint32_t>(size[1])),
        CloudsKit::groups(static_cast<std::uint32_t>(layers), static_cast<std::uint32_t>(each))};
}

// How high over its base a cumulus gets at most (m): clouds_low_shapes.glsl, cumulus().
float highest_cumulus(float tall, float apart, float depth) {
    const float widest = 0.48F * 0.46F * apart;
    return std::min(widest * (0.8F + 1.9F * tall), 1.5F * depth);
}

}  // namespace

CloudsAround::CloudsAround(RenderContext& ctx, const clouds::Weather& weather,
                           const std::vector<clouds::Place>& places, VkSampler across)
    : ctx_(ctx), weather_(weather) {
    kit_ = std::make_unique<CloudsKit>(ctx_.gpu(), across, 16);
    CloudsKit& kit = *kit_;
    shapes_ = true;
    glows_ = true;
    air_ = {VIPER_BOX_HIGH_M, gpu::box_voxel(0), 1.0e6F, 0.0F};
    low_ = VIPER_BOX_HIGH_M;
    for (const clouds::Place& p : places) {
        const bool heaps = p.heaps > 0.0F;
        const bool sheet = p.closed > 0.2F;
        if (!heaps && !sheet) {
            continue;
        }
        const float tops = heaps ? highest_cumulus(p.tall, weather.heap, weather.depth) : 0.0F;
        low_ = std::min(low_, p.base);
        high_ = std::max(high_, p.base + std::max(tops, sheet ? p.deep + 200.0F : 0.0F) + 150.0F);
    }
    low_ = std::min(low_, high_);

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
    places_ = kit.map(places);
    noise = kit.small_eddies(true);
    veils = kit.veils(weather, veil_numbers);
    if (!kit.ok()) {
        VIPER_LOG_ERROR("render", "clouds: the weather around the aircraft could not be made");
        return;
    }
    store_set_ = kit.set(
        {{4, wet_.view, kRead}, {5, places_.view, kRead}, {6, field.view}, {8, occupied_.view}});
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
}

CloudsAround::~CloudsAround() {
    kit_.reset();
    for (Image* i : {&field, &noise, &clear, &open, &sun, &veils, &places_, &wet_, &occupied_,
                     &ways_[0], &ways_[1]}) {
        ctx_.gpu().destroy_later(*i);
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

gpu::WeatherPush CloudsAround::push_for(const Part& part) const {
    gpu::WeatherPush push{};
    push.to_sun = {to_sun_.x, to_sun_.y, to_sun_.z, 0.0F};
    push.air = {VIPER_BOX_HIGH_M, gpu::box_voxel(part.box), 1.0e6F, 0.0F};
    push.heaps = {weather_.heap, weather_.heap_tall, 0.0F, 0.0F};
    push.deck = {weather_.cell, weather_.roll_long, weather_.rolls, 0.0F};
    push.lid_m = weather_.depth + 200.0F;
    push.swell_m = 0.45F * weather_.cells * std::min(weather_.depth, 700.0F);
    push.seed = static_cast<int>(weather_.seed) * 1000;
    push.crowded = 1.0F;  // these are shapes
    push.before.x = VIPER_WEATHER_SHAPE_WATER;
    push.most_high = VIPER_WEATHER_SHAPE_WATER;
    push.box = part.box;
    push.middle = {middle_.x, middle_.y};
    push.from_x = part.from[0];
    push.from_y = part.from[1];
    push.first = part.first;
    return push;
}

bool CloudsAround::make_all() {
    Gpu& g = ctx_.gpu();
    CloudsKit& kit = *kit_;
    constexpr VkPipelineStageFlags2 kCompute = VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT;
    g.submit_now([&](VkCommandBuffer cmd) {
        for (Image* i : {&field, &occupied_, &ways_[0], &ways_[1], &clear, &sun, &open}) {
            transition(cmd, *i, kGeneral, VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT,
                       VK_ACCESS_2_MEMORY_WRITE_BIT);
        }
    });
    constexpr std::array<int, 2> kAll{VIPER_BOX_SIZE, VIPER_BOX_SIZE};
    constexpr std::array<int, 2> kCells{VIPER_BOX_CLEAR_SIZE, VIPER_BOX_CLEAR_SIZE};
    // In pieces: one long piece of work would hold up all else that is drawn.
    constexpr int kAtOnce = 40;
    for (int box = 0; box < VIPER_BOXES; ++box) {
        for (int first = 0; first < gpu::box_layers(box); first += kAtOnce) {
            const Part part{.box = box, .size = kAll, .first = first, .layers = kAtOnce};
            g.submit_now([&](VkCommandBuffer cmd) {
                kit.run(cmd, "clouds_boxes_store.comp", store_set_, push_for(part),
                        groups(part.size, part.layers, 8));
            });
        }
        g.submit_now([&](VkCommandBuffer cmd) {
            gpu::WeatherPush push = push_for({.box = box});
            for (push.axis = 0; push.axis < 3; ++push.axis) {
                kit.run(cmd, "clouds_boxes_clear.comp",
                        clear_sets_[static_cast<std::size_t>(push.axis)], push,
                        groups(kCells, VIPER_BOX_CLEAR_LAYERS, 4));
            }
        });
    }
    g.submit_now([&](VkCommandBuffer cmd) {
        for (Image* i : {&field, &clear}) {
            transition(cmd, *i, kRead, VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT | kCompute,
                       VK_ACCESS_2_SHADER_SAMPLED_READ_BIT);
        }
    });
    return kit.ok();
}

CloudsField::Changed CloudsAround::prepare(PrepareContext& ctx, const Now& now, Image& ground) {
    if (!made_) {
        middle_ = now.eye;
        made_ = make_all();
        VIPER_LOG_INFO("render",
                       "clouds: around {:.0f}, {:.0f} m, from {:.0f} to {:.0f} m over {:.0f} m",
                       middle_.x, middle_.y, low_, high_, weather_.base);
    }
    const double moved = lit_ ? apart(now.sun, lit_by_) : 1.0;
    if (moved > kSunFar) {
        to_sun_ = now.field_sun;
        std::vector<int> grounds;
        for (int box = 0; box < VIPER_BOXES; ++box) {
            grounds.push_back(box);
        }
        std::vector<int> slabs;
        for (int i = 0; i < kSlabs; ++i) {
            slabs.push_back(i);
        }
        light(ctx, ground, grounds, slabs);
        lit_ = true;
        lit_by_ = now.sun;
        next_part_ = 0;
        throw_left_ = kThrownTurns * kSlabs;
        std::vector<Throw> guess;
        for (int box = 0; box < VIPER_BOXES; ++box) {
            guess.push_back(
                {kLayered,
                 {.box = box, .size = {VIPER_BOX_LIGHT_SIZE, VIPER_BOX_LIGHT_SIZE}, .layers = 1}});
        }
        throw_light(ctx, std::move(guess));
        return {.ground = true, .all = true};
    }
    if (throw_left_ > 0) {
        // At random first, as light gets far that way, then evenly, which takes the noise out.
        constexpr int kAtOnce = 16;
        std::vector<Throw> throws;
        for (int i = 0; i < kAtOnce && throw_left_ > 0; ++i, --throw_left_) {
            const int done = kThrownTurns * kSlabs - throw_left_;
            const int turn = done / kSlabs;
            throws.push_back({turn < kThrownTurns - 2 ? turn : kEven, slab(done % kSlabs)});
        }
        throw_light(ctx, std::move(throws));
        return {.all = true};
    }
    if (next_part_ == 0 && moved <= kSunJump) {
        return {};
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
        light(ctx, ground, these.first == 0 ? std::vector<int>{these.box} : std::vector<int>{},
              {part});
        return {.ground = part + 1 == kSlabs};
    }
    constexpr int kEach = VIPER_BOX_LIGHT_SIZE / kRows;
    Part rows = slab((part - kSlabs) / kEach);
    rows.from[1] = (part - kSlabs) % kEach * kRows;
    rows.size[1] = kRows;
    throw_light(ctx, {{kEven, rows}});
    return {};
}

void CloudsAround::light(PrepareContext& ctx, Image& ground, std::vector<int> grounds,
                         std::vector<int> slabs) {
    if (ground_ != ground.image) {
        kit_->write(ground_set_, {{6, ground.view}});
        kit_->write(sun_set_, {{1, ground.view, kRead}});
        ground_ = ground.image;
    }
    if (!grounds.empty()) {
        ctx.graph.add_pass(
            "clouds light", {{&field, Use::SampledCompute}, {&ground, Use::StorageReadWrite}},
            [this, grounds = std::move(grounds)](PassContext& c) {
                constexpr std::array<int, 2> kAll{VIPER_BOX_GROUND_SIZE, VIPER_BOX_GROUND_SIZE};
                for (const int box : grounds) {
                    kit_->run(c.cmd, "clouds_weather_sun.comp+GROUND+CLOUD_BOXES", ground_set_,
                              push_for({.box = box}), groups(kAll, 1));
                }
            });
    }
    ctx.graph.add_pass(
        "clouds light",
        {{&field, Use::SampledCompute}, {&ground, Use::SampledCompute}, {&sun, Use::StorageWrite}},
        [this, slabs = std::move(slabs)](PassContext& c) {
            for (const int i : slabs) {
                const Part part = slab(i);
                kit_->run(c.cmd, "clouds_weather_sun.comp+CLOUD_BOXES", sun_set_, push_for(part),
                          groups(part.size, part.layers));
            }
        });
}

void CloudsAround::throw_light(PrepareContext& ctx, std::vector<Throw> throws) {
    ctx.graph.add_pass("clouds light",
                       {{&field, Use::SampledCompute},
                        {&sun, Use::SampledCompute},
                        {&clear, Use::SampledCompute},
                        {&open, Use::StorageReadWrite}},
                       [this, throws = std::move(throws)](PassContext& c) {
                           for (const Throw& t : throws) {
                               gpu::WeatherPush push = push_for(t.part);
                               push.axis = t.turn;
                               kit_->run(c.cmd, "clouds_weather_thrown.comp+CLOUD_BOXES",
                                         thrown_set_, push, groups(t.part.size, t.part.layers));
                           }
                       });
}

}  // namespace viper::render
