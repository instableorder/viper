#include "clouds_weather_pass.hpp"

#include "shader_types.hpp"

#include <viper/core/log.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <memory>
#include <string>
#include <utility>
#include <vector>

namespace viper::render {

namespace {

constexpr std::uint32_t kClearLayers = VIPER_WEATHER_CLEAR_LAYERS * VIPER_WEATHER_CLEAR_KINDS;

constexpr std::uint32_t kFieldMips = 6;
constexpr std::uint32_t kSoftMips = 4;

constexpr VkImageLayout kGeneral = CloudsKit::kGeneral;
constexpr VkImageLayout kRead = CloudsKit::kRead;

// One minus the cosine of the way the sun has gone. The light on clouds is made again after half a
// degree,
constexpr double kSunJump = 3.8e-5;
// on heaps of cloud, where it changes faster than on sheets, after a tenth, some 24 s,
constexpr double kGlowSunJump = 1.5e-6;
// and at once after three.
constexpr double kSunFar = 1.4e-3;

ImageDesc volume(VkFormat format, int size, int layers, std::uint32_t mips = 1) {
    return CloudsKit::volume(format, size, layers, mips);
}
std::uint32_t groups(std::uint32_t cells) {
    return CloudsKit::groups(cells);
}

}  // namespace

bool CloudsWeather::stir(CloudsKit& kit, const clouds::Weather& weather) {
    Gpu& g = ctx_.gpu();
    const clouds::AirBox box = clouds::air_box(weather);
    air_ = {box.high, box.voxel_m(), box.split, box.gap};
    shapes_ = weather.heap > 0.0F || weather.crowded;
    glows_ = shapes_ || weather.glows;
    layered_ = weather.rolls > 0.0F || clouds::lid_over(weather) > 0.0F;
    constexpr float kValleys = 600.0F;  // where most of the ground lies that they stand over
    over_ground_ = std::max(weather.base - kValleys, 300.0F);
    most_water_ = shapes_ ? VIPER_WEATHER_SHAPE_WATER : VIPER_WEATHER_WATER_MOST;
    field = kit.image(volume(VK_FORMAT_R8G8_UNORM, box.across, box.layers, kFieldMips),
                      "weather field");
    Image occupied = kit.image(volume(VK_FORMAT_R32_SFLOAT, VIPER_WEATHER_CLEAR_SIZE, kClearLayers),
                               "weather occupied");
    Buffer highest = g.create_buffer(16, VK_BUFFER_USAGE_STORAGE_BUFFER_BIT, true, "weather top");
    constexpr std::size_t kColumns = std::size_t{VIPER_WEATHER_COLUMNS} * VIPER_WEATHER_COLUMNS;
    Buffer columns = g.create_buffer(kColumns * sizeof(float2), VK_BUFFER_USAGE_STORAGE_BUFFER_BIT,
                                     true, "weather columns");
    VkImageView field_top = VK_NULL_HANDLE;
    Image places;
    bool ok = kit.ok() && highest.mapped != nullptr && columns.mapped != nullptr;

    gpu::WeatherPush push{};
    push.air = {air_[0], air_[1], air_[2], air_[3]};
    // The banks' optical depth over their thickness (WEATHER_EXTINCTION), as they are not full of
    // cloud.
    push.most_high =
        weather.bank_deep > 0.0F ? weather.bank_deep / (0.20F * 0.7F * weather.bank_depth) : 0.45F;
    // Here and there small eddies add as much again.
    most_high_ = 2.0F * push.most_high;
    push.growth = weather.growth;
    push.fray =
        2.9F * clouds::eddy_falloff(weather);  // what one eddy's shape spreads by on average
    push.seed = static_cast<int>(weather.seed) * 1000;
    push.lid_m = weather.depth + 200.0F;
    push.swell_m = 0.45F * weather.cells * std::min(weather.depth, 700.0F);
    const std::vector<clouds::Eddies> sizes = clouds::eddy_sizes(weather);
    Image before;
    std::array<Image, 3> without;  // the water without the eddies that make the surface of cumulus:
                                   // narrower than 2 km, 500 m, 130 m
    for (std::size_t i = 0; ok && i < sizes.size(); ++i) {
        const clouds::Eddies& e = sizes[i];
        const bool last = i + 1 == sizes.size();
        push.cells = {VIPER_WEATHER_TILE_M / static_cast<float>(e.along),
                      VIPER_WEATHER_TILE_M / static_cast<float>(e.across), e.layer_m(), e.low};
        push.eddy_m = e.wide;
        push.drawn = e.drawn;
        push.flat_m = e.flat;
        push.tall_m = e.tall;
        push.flat_middle = clouds::eddy_middle(e.layer_m(), e.flat);
        push.tall_middle = clouds::eddy_middle(e.layer_m(), e.tall);
        push.axis = static_cast<int>(i);
        const auto grid = [&](VkFormat format, std::string_view name) {
            ImageDesc d = volume(format, e.across, e.layers);
            d.extent.width = static_cast<std::uint32_t>(e.along);
            return kit.image(d, name);
        };
        Image force = grid(VK_FORMAT_R16_SFLOAT, "weather force");
        Image water = grid(VK_FORMAT_R32_SFLOAT, "weather water");
        const std::vector<float4> still = clouds::eddy_air(weather, e);
        Buffer air = g.create_buffer(still.size() * sizeof(float4),
                                     VK_BUFFER_USAGE_STORAGE_BUFFER_BIT, true, "weather air");
        Buffer mean = g.create_buffer(still.size() * sizeof(float),
                                      VK_BUFFER_USAGE_STORAGE_BUFFER_BIT, false, "weather mean");
        ok = kit.ok() && air.mapped != nullptr && mean.buffer != VK_NULL_HANDLE;
        if (ok) {
            std::memcpy(air.mapped, still.data(), still.size() * sizeof(float4));
            const VkDescriptorSet set = kit.set({{0, i == 0 ? water.view : before.view},
                                                 {1, force.view},
                                                 {6, water.view},
                                                 {7, force.view}},
                                                {{10, &air}, {11, &mean}});
            const std::array<std::uint32_t, 3> all{groups(static_cast<std::uint32_t>(e.along)),
                                                   groups(static_cast<std::uint32_t>(e.across)),
                                                   groups(static_cast<std::uint32_t>(e.layers))};
            // The finest ones in pieces: one long piece of work would hold up all else that is
            // drawn.
            constexpr std::uint32_t kAtOnce = 4;
            const auto in_pieces = [&](const std::string& shader, VkDescriptorSet with) {
                for (std::uint32_t from = 0; from < all[2]; from += kAtOnce) {
                    push.first = static_cast<int>(from * 8);
                    g.submit_now([&](VkCommandBuffer cmd) {
                        kit.run(cmd, shader, with, push,
                                {all[0], all[1], std::min(kAtOnce, all[2] - from)});
                    });
                }
                push.first = 0;
            };
            const auto at_each_height = [&] {
                g.submit_now([&](VkCommandBuffer cmd) {
                    kit.run(cmd, "clouds_weather_eddies.comp+MEAN", set, push,
                            {1, 1, static_cast<std::uint32_t>(e.layers)});
                });
            };
            g.submit_now([&](VkCommandBuffer cmd) {
                for (Image* image : {&force, &water}) {
                    transition(cmd, *image, kGeneral, VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
                               VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT);
                }
            });
            in_pieces("clouds_weather_eddies.comp+FORCE", set);
            at_each_height();
            in_pieces("clouds_weather_eddies.comp", set);
            push.before = {e.low, e.high - e.low, box.ends, 0.0F};
            if (last) {
                const VkDescriptorSet done = kit.set(
                    {{0, water.view}, {1, force.view}, {7, force.view}}, {{10, &air}, {11, &mean}});
                in_pieces("clouds_weather_eddies.comp+SLOPE", done);
                at_each_height();
                const VkDescriptorSet looks =
                    kit.set({{0, water.view}}, {{10, &air}, {11, &columns}});
                g.submit_now([&](VkCommandBuffer cmd) {
                    kit.run(cmd, "clouds_weather_columns.comp", looks, push,
                            {VIPER_WEATHER_COLUMNS / 8, VIPER_WEATHER_COLUMNS / 8, 1});
                });
                std::vector<float> low(kColumns);
                std::vector<float> high(kColumns);
                const auto* const wettest = static_cast<const float2*>(columns.mapped);
                for (std::size_t c = 0; c < kColumns; ++c) {
                    low[c] = wettest[c].x;
                    high[c] = wettest[c].y;
                }
                constexpr float kNone = 1.0e3F;
                // All of it is a deck without a hole, not one that is about to have some.
                const auto closed = [](float share) { return share >= 1.0F ? 0.6F : 0.0F; };
                push.dry = weather.cover > 0.0F
                               ? clouds::dryness(low, weather.cover) - closed(weather.cover)
                               : kNone;
                push.dry_high = weather.banks > 0.0F ? clouds::dryness(high, weather.banks) -
                                                           2.0F * closed(weather.banks)
                                                     : kNone;
                if (weather.banks >= 1.0F) {
                    // The wettest place of a deep layer says little about the rest of it.
                    push.dry_high =
                        std::min(push.dry_high,
                                 -1.5F * std::clamp(weather.bank_depth / 2500.0F, 0.0F, 1.0F));
                }
                float together = 0.0F;
                for (const clouds::Eddies& other : sizes) {
                    together += other.strength[0] * other.strength[0];
                }
                // A heap of any width takes 0.23 of its cell, and the four widths come to 3 times
                // as many as the widest: from the share of the sky they cover follows how many
                // there are. The small pieces round them take some of it.
                // The share of a bell curve that lies above it.
                const float share = std::clamp(weather.cover, 0.02F, 0.95F);
                const float edge = 4.91F * (std::pow(1.0F - share, 0.14F) - std::pow(share, 0.14F));
                push.heaps = {weather.heap, weather.heap_tall, edge, weather.rows};
                push.crowded = weather.crowded ? 1.0F : 0.0F;
                push.wisps = weather.wisps;
                push.deck = {weather.cell, weather.roll_long, weather.rolls, weather.bank_folds};
                push.upper = {clouds::upper_base(weather), weather.bank_depth, weather.banks,
                              weather.bank_cell};
                // How far eddies change the water, over the narrowest.
                std::array<float, 3> by{};
                for (const clouds::Eddies& other : sizes) {
                    const float square = other.strength[0] * other.strength[0];
                    by[0] += other.wide > 500.0F ? square : 0.0F;
                    by[1] += other.wide > 500.0F && other.wide < 2000.0F ? square : 0.0F;
                    by[2] += other.wide < 500.0F && other.wide > 130.0F ? square : 0.0F;
                }
                push.surface = {2.9F * std::sqrt(by[0]) / e.strength[0],
                                2.9F * std::sqrt(by[1]) / e.strength[0],
                                2.9F * std::sqrt(by[2]) / e.strength[0],
                                weather.glows ? 4.0F : 1.0F};
                push.upper_kind = static_cast<int>(weather.upper);
                push.to_sun = {0.0F, static_cast<float>(weather.storms), weather.storm_top,
                               2.9F * std::sqrt(together) / e.strength[0]};
                std::memset(highest.mapped, 0, 16);
                field_top = g.create_view(field, VK_IMAGE_VIEW_TYPE_3D, 0, 1);
                // The eddies of a deep field are not as narrow as that: then it holds all there
                // are.
                const VkImageView from_130m =
                    without[2].view != VK_NULL_HANDLE ? without[2].view : water.view;
                const bool by_place = weather.closing >= 0.0F;
                const VkDescriptorSet store = kit.set({{0, water.view},
                                                       {1, force.view},
                                                       {2, without[0].view},
                                                       {3, without[1].view},
                                                       {4, from_130m},
                                                       {6, field_top},
                                                       {8, occupied.view}},
                                                      {{10, &air}, {11, &mean}, {12, &highest}});
                if (by_place) {
                    places = kit.map(clouds::places(weather));
                    kit.write(store, {{5, places.view, kRead}});
                }
                g.submit_now([&](VkCommandBuffer cmd) {
                    for (Image* image : {&field, &occupied}) {
                        transition(cmd, *image, kGeneral, VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT,
                                   VK_ACCESS_2_MEMORY_WRITE_BIT);
                    }
                    const VkClearColorValue none{};
                    const VkImageSubresourceRange whole{VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};
                    vkCmdClearColorImage(cmd, occupied.image, kGeneral, &none, 1, &whole);
                    memory_barrier(cmd, VK_PIPELINE_STAGE_2_CLEAR_BIT,
                                   VK_ACCESS_2_TRANSFER_WRITE_BIT,
                                   VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
                                   VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT);
                    kit.run(
                        cmd,
                        by_place ? "clouds_weather_store.comp+PLACES" : "clouds_weather_store.comp",
                        store, push,
                        {groups(field.extent.width), groups(field.extent.height),
                         groups(field.extent.depth)});
                    CloudsKit::fill_mips(cmd, field);
                });
            }
        }
        const float last_wide = i > 0 ? sizes[i - 1].wide : 0.0F;
        if (last_wide > 2000.0F && last_wide < 4000.0F) {
            without[0] = std::move(before);
        } else if (last_wide > 500.0F && last_wide < 1000.0F) {
            without[1] = std::move(before);
        } else if (last_wide > 130.0F && last_wide < 250.0F) {
            without[2] = std::move(before);
        } else {
            g.destroy(before);
        }
        g.destroy(force);
        g.destroy(air);
        g.destroy(mean);
        before = std::move(water);
        ok = ok && kit.ok();
    }
    g.destroy(before);
    g.destroy(without[0]);
    g.destroy(without[1]);
    g.destroy(without[2]);
    if (ok) {
        std::uint32_t top = 0;
        std::memcpy(&top, highest.mapped, sizeof top);
        high_ = static_cast<float>(top) * box.layer_m() - VIPER_WEATHER_FIELD_FLOOR_M;
        high_ += high_ > box.split ? box.gap : 0.0F;
        ok = high_ > 0.0F && look_around(kit, occupied);
    }
    g.destroy_later(field_top);
    g.destroy(places);
    g.destroy(occupied);
    g.destroy(columns);
    g.destroy(highest);
    return ok;
}

bool CloudsWeather::look_around(CloudsKit& kit, const Image& occupied) {
    Gpu& g = ctx_.gpu();
    noise = kit.small_eddies(shapes_);
    clear = kit.image(volume(VK_FORMAT_R8_UNORM, VIPER_WEATHER_CLEAR_SIZE, kClearLayers),
                      "weather clear air");
    soft = kit.image(
        volume(VK_FORMAT_R8_UNORM, VIPER_WEATHER_SOFT_SIZE, VIPER_WEATHER_SOFT_LAYERS, kSoftMips),
        "weather soft cloud");
    open = kit.image(volume(glows_ ? VK_FORMAT_R16G16B16A16_SFLOAT : VK_FORMAT_R8G8_UNORM,
                            VIPER_WEATHER_LIGHT_SIZE, VIPER_WEATHER_LIGHT_LAYERS),
                     "weather openness");
    sun = kit.image(
        volume(VK_FORMAT_R16G16_SFLOAT, VIPER_WEATHER_LIGHT_SIZE, VIPER_WEATHER_LIGHT_LAYERS),
        "weather sun");
    Image way = kit.image(volume(VK_FORMAT_R32_SFLOAT, VIPER_WEATHER_CLEAR_SIZE, kClearLayers),
                          "weather ways");
    VkImageView soft_top = VK_NULL_HANDLE;
    if (kit.ok()) {
        soft_top = g.create_view(soft, VK_IMAGE_VIEW_TYPE_3D, 0, 1);
        const VkDescriptorSet soft_set =
            kit.set({{0, field.view}, {6, soft_top}, {8, occupied.view}});
        const std::array<VkDescriptorSet, 2> clear_sets{
            kit.set({{0, occupied.view}, {8, way.view}, {9, clear.view}}),
            kit.set({{0, way.view}, {8, occupied.view}, {9, clear.view}})};
        const VkDescriptorSet open_set = kit.set({{0, field.view}, {6, open.view}});
        gpu::WeatherPush push{};
        push.crowded = shapes_ ? 1.0F : 0.0F;
        push.air = {air_[0], air_[1], air_[2], air_[3]};
        g.submit_now([&](VkCommandBuffer cmd) {
            for (Image* i : {&clear, &soft, &open, &sun, &way}) {
                transition(cmd, *i, kGeneral, VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT,
                           VK_ACCESS_2_MEMORY_WRITE_BIT);
            }
            kit.run(cmd, "clouds_weather_soft.comp", soft_set, push,
                    {VIPER_WEATHER_SOFT_SIZE / 8, VIPER_WEATHER_SOFT_SIZE / 8,
                     VIPER_WEATHER_SOFT_LAYERS / 8});
            CloudsKit::fill_mips(cmd, soft);
            for (push.axis = 0; push.axis < 3; ++push.axis) {
                kit.run(
                    cmd, "clouds_weather_clear.comp",
                    clear_sets[static_cast<std::size_t>(push.axis % 2)], push,
                    {VIPER_WEATHER_CLEAR_SIZE / 8, VIPER_WEATHER_CLEAR_SIZE / 8, kClearLayers / 4});
            }
            if (!glows_) {
                kit.run(cmd, "clouds_weather_open.comp", open_set, push,
                        {VIPER_WEATHER_LIGHT_SIZE / 8, VIPER_WEATHER_LIGHT_SIZE / 8,
                         VIPER_WEATHER_LIGHT_LAYERS / 8});
            }
            for (Image* i : {&field, &clear, &soft, &open}) {
                transition(cmd, *i, kRead,
                           VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT |
                               VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
                           VK_ACCESS_2_SHADER_SAMPLED_READ_BIT);
            }
        });
    }
    g.destroy_later(soft_top);
    g.destroy(way);
    return kit.ok();
}

CloudsWeather::CloudsWeather(RenderContext& ctx, const clouds::Weather& weather, VkSampler across)
    : ctx_(ctx), across_(across) {
    Gpu& g = ctx_.gpu();
    bool made = false;
    {
        CloudsKit kit(g, across_, 32);
        made = stir(kit, weather);
        veils = kit.veils(weather, veil_numbers);
        made = made && kit.ok();
    }
    if (!made) {
        VIPER_LOG_ERROR("render", "clouds: the weather could not be made, or has no cloud");
        return;
    }
    light_ = std::make_unique<CloudsKit>(g, across_, 3);
    light_set_ = light_->set({{0, field.view, kRead}, {6, sun.view}});
    ground_set_ = light_->set({{0, field.view, kRead}});
    thrown_set_ = light_->set({{0, field.view, kRead},
                               {1, sun.view, kRead},
                               {2, clear.view, kRead},
                               {3, open.view},
                               {6, open.view}});
    ok_ = light_->ok();
    VIPER_LOG_INFO("render",
                   "clouds: {} (cover {:.2f}, depth {:.0f} m), tops up to {:.0f} m above the base",
                   weather.name, weather.cover, weather.depth, high_);
}

CloudsWeather::~CloudsWeather() {
    for (Image* i : {&field, &noise, &clear, &soft, &open, &sun, &veils}) {
        ctx_.gpu().destroy_later(*i);
    }
}

CloudsField::Changed CloudsWeather::prepare(PrepareContext& ctx, const Now& now, Image& ground) {
    const double moved = lit_ ? apart(now.sun, lit_by_) : 1.0;
    if (moved > kSunFar) {
        add_light_pass(ctx, now.field_sun, ground, 0, kLightParts);
        lit_ = true;
        lit_by_ = now.sun;
        next_part_ = 0;
        return {.ground = true, .all = true};
    }
    if (throw_left_ > 0) {
        add_thrown_pass(ctx, now.field_sun, 0);
        return {.all = true};
    }
    if (next_part_ == 0 && moved <= (glows_ ? kGlowSunJump : kSunJump)) {
        return {};
    }
    // A part in each frame, or every such round would show as a jerk.
    const int part = next_part_;
    if (part < kLightParts) {
        add_light_pass(ctx, now.field_sun, ground, part, 1);
    } else {
        add_thrown_pass(ctx, now.field_sun, part - kLightParts);
    }
    lit_by_ = part == 0 ? now.sun : lit_by_;
    next_part_ = (part + 1) % (kLightParts + (glows_ ? kThrownSlices : 0));
    return {.ground = part + 1 == kLightParts};
}

void CloudsWeather::add_light_pass(PrepareContext& ctx, float3 to_sun, Image& ground, int first,
                                   int parts) {
    if (ground_ != ground.image) {
        light_->write(ground_set_, {{6, ground.view}});
        light_->write(light_set_, {{1, ground.view, kRead}});
        ground_ = ground.image;
    }
    gpu::WeatherPush push{};
    push.to_sun = {to_sun.x, to_sun.y, to_sun.z, 0.0F};
    push.before.z = over_ground_;
    push.crowded = shapes_ ? 1.0F : 0.0F;
    push.air = {air_[0], air_[1], air_[2], air_[3]};
    ctx.graph.add_pass(
        "clouds light", {{&field, Use::SampledCompute}, {&ground, Use::StorageReadWrite}},
        [this, push, first, parts](PassContext& c) mutable {
            constexpr int kRows = VIPER_WEATHER_GROUND_SIZE / kLightParts;
            push.first = first * kRows;
            light_->run(
                c.cmd, "clouds_weather_sun.comp+GROUND", ground_set_, push,
                {VIPER_WEATHER_GROUND_SIZE / 8, static_cast<std::uint32_t>(parts * kRows / 8), 1});
        });
    ctx.graph.add_pass(
        "clouds light",
        {{&field, Use::SampledCompute}, {&ground, Use::SampledCompute}, {&sun, Use::StorageWrite}},
        [this, push, first, parts](PassContext& c) mutable {
            constexpr int kPart = VIPER_WEATHER_LIGHT_LAYERS / kLightParts;
            constexpr std::uint32_t kAcross = VIPER_WEATHER_LIGHT_SIZE / 8;
            push.first = first * kPart;
            light_->run(c.cmd, "clouds_weather_sun.comp", light_set_, push,
                        {kAcross, kAcross, static_cast<std::uint32_t>(parts * kPart)});
        });
    if (glows_ && parts == kLightParts) {
        throw_left_ = kThrownTurns * kThrownSlabs;
        add_thrown_pass(ctx, to_sun, 0);
    }
}

void CloudsWeather::add_thrown_pass(PrepareContext& ctx, float3 to_sun, int slice) {
    // Numbers of clouds_weather_thrown.comp.
    constexpr int kGuess = -1;
    constexpr int kEven = -2;
    constexpr int kLayered = -3;
    constexpr std::uint32_t kAcross = VIPER_WEATHER_LIGHT_SIZE / 8;
    constexpr int kLayers = VIPER_WEATHER_LIGHT_LAYERS / kThrownSlabs;
    struct Piece {
        int turn;
        int first_layer;
        int first_row;
        std::array<std::uint32_t, 3> size;
    };
    std::vector<Piece> pieces;
    if (throw_left_ > 0) {
        const int all = kThrownTurns * kThrownSlabs;
        if (throw_left_ == all) {
            // Layers are done by columns.
            pieces.push_back(
                layered_ ? Piece{kLayered, 0, 0, {kAcross, kAcross, 1}}
                         : Piece{kGuess, 0, 0, {kAcross, kAcross, VIPER_WEATHER_LIGHT_LAYERS}});
        }
        constexpr int kAtOnce = 4;
        for (int i = 0; i < kAtOnce && throw_left_ > 0; ++i, --throw_left_) {
            const int piece = all - throw_left_;
            const int turn = piece / kThrownSlabs;
            // At random first, as light gets far that way, then evenly, which takes the noise out.
            pieces.push_back({turn < kThrownTurns - 2 ? turn : kEven,
                              piece % kThrownSlabs * kLayers,
                              0,
                              {kAcross, kAcross, static_cast<std::uint32_t>(kLayers)}});
        }
    } else {
        const int rows = static_cast<int>(kAcross);
        pieces.push_back({kEven,
                          slice / rows * kLayers,
                          8 * (slice % rows),
                          {kAcross, 1, static_cast<std::uint32_t>(kLayers)}});
    }
    gpu::WeatherPush push{};
    push.to_sun = {to_sun.x, to_sun.y, to_sun.z, 0.0F};
    push.crowded = shapes_ ? 1.0F : 0.0F;
    push.before.x = most_water_;
    push.most_high = most_high_;
    push.before.z = over_ground_;
    push.air = {air_[0], air_[1], air_[2], air_[3]};
    ctx.graph.add_pass("clouds light",
                       {{&field, Use::SampledCompute},
                        {&sun, Use::SampledCompute},
                        {&clear, Use::SampledCompute},
                        {&open, Use::StorageReadWrite}},
                       [this, push, pieces = std::move(pieces)](PassContext& c) mutable {
                           for (const Piece& piece : pieces) {
                               push.axis = piece.turn;
                               push.first = piece.first_layer;
                               push.before.y = static_cast<float>(piece.first_row);
                               light_->run(c.cmd, "clouds_weather_thrown.comp", thrown_set_, push,
                                           piece.size);
                           }
                       });
}

}  // namespace viper::render
