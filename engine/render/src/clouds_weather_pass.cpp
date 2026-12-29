#include "clouds_weather_pass.hpp"

#include "shader_types.hpp"

#include <viper/core/log.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <map>
#include <memory>
#include <string>
#include <utility>
#include <vector>

namespace viper::render {

namespace {

constexpr std::uint32_t kClearLayers = VIPER_WEATHER_CLEAR_LAYERS * VIPER_WEATHER_CLEAR_KINDS;

constexpr VkImageLayout kGeneral = VK_IMAGE_LAYOUT_GENERAL;
constexpr VkImageLayout kRead = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
constexpr std::uint32_t kStorage = 6;  // the bindings from here on are storage images
constexpr std::uint32_t kBuffers = 10;
constexpr std::uint32_t kBindings = 13;
constexpr std::uint32_t kFieldMips = 6;
constexpr std::uint32_t kSoftMips = 4;

ImageDesc volume(VkFormat format, int size, int layers, std::uint32_t mips = 1) {
    ImageDesc d;
    d.format = format;
    d.extent = {static_cast<std::uint32_t>(size), static_cast<std::uint32_t>(size),
                static_cast<std::uint32_t>(layers)};
    d.mips = mips;
    d.type = VK_IMAGE_TYPE_3D;
    d.view_type = VK_IMAGE_VIEW_TYPE_3D;
    d.usage = VK_IMAGE_USAGE_SAMPLED_BIT | VK_IMAGE_USAGE_STORAGE_BIT |
              VK_IMAGE_USAGE_TRANSFER_SRC_BIT | VK_IMAGE_USAGE_TRANSFER_DST_BIT;
    return d;
}

// What one shader has written the next one reads.
void in_turn(VkCommandBuffer cmd) {
    memory_barrier(cmd, VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
                   VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT, VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
                   VK_ACCESS_2_SHADER_SAMPLED_READ_BIT | VK_ACCESS_2_SHADER_STORAGE_READ_BIT |
                       VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT);
}

std::uint32_t groups(std::uint32_t cells, std::uint32_t each = 8) {
    return (cells + each - 1) / each;
}

// Each mip out of the one before. All in the layout GENERAL, the first written by a shader.
void fill_mips(VkCommandBuffer cmd, const Image& image) {
    memory_barrier(cmd, VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
                   VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT, VK_PIPELINE_STAGE_2_BLIT_BIT,
                   VK_ACCESS_2_TRANSFER_READ_BIT | VK_ACCESS_2_TRANSFER_WRITE_BIT);
    const auto side = [](std::uint32_t n, std::uint32_t mip) {
        return static_cast<std::int32_t>(std::max(n >> mip, 1U));
    };
    for (std::uint32_t mip = 1; mip < image.mips; ++mip) {
        VkImageBlit r{};
        r.srcSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, mip - 1, 0, image.layers};
        r.dstSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, mip, 0, image.layers};
        r.srcOffsets[1] = {side(image.extent.width, mip - 1), side(image.extent.height, mip - 1),
                           side(image.extent.depth, mip - 1)};
        r.dstOffsets[1] = {side(image.extent.width, mip), side(image.extent.height, mip),
                           side(image.extent.depth, mip)};
        vkCmdBlitImage(cmd, image.image, kGeneral, image.image, kGeneral, 1, &r, VK_FILTER_LINEAR);
        memory_barrier(cmd, VK_PIPELINE_STAGE_2_BLIT_BIT, VK_ACCESS_2_TRANSFER_WRITE_BIT,
                       VK_PIPELINE_STAGE_2_BLIT_BIT | VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
                       VK_ACCESS_2_TRANSFER_READ_BIT | VK_ACCESS_2_TRANSFER_WRITE_BIT |
                           VK_ACCESS_2_SHADER_SAMPLED_READ_BIT);
    }
}

}  // namespace

// All shaders take the same kind of set: textures, storage images and buffers by their binding.
class WeatherKit {
public:
    struct Bound {
        std::uint32_t binding;
        VkImageView view;
        VkImageLayout layout = kGeneral;
    };

    WeatherKit(Gpu& gpu, VkSampler sampler, std::uint32_t sets) : gpu_(gpu), sampler_(sampler) {
        std::vector<BindingDesc> bindings;
        bindings.reserve(kBindings);
        for (std::uint32_t b = 0; b < kBindings; ++b) {
            bindings.push_back({b,
                                b < kStorage   ? VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER
                                : b < kBuffers ? VK_DESCRIPTOR_TYPE_STORAGE_IMAGE
                                               : VK_DESCRIPTOR_TYPE_STORAGE_BUFFER,
                                VK_SHADER_STAGE_COMPUTE_BIT});
        }
        set_layout_ = create_set_layout(gpu, bindings);
        layout_ = create_pipeline_layout(gpu, {&set_layout_, 1}, sizeof(gpu::WeatherPush));
        const std::array<VkDescriptorPoolSize, 3> sizes{
            {{VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, sets * kStorage},
             {VK_DESCRIPTOR_TYPE_STORAGE_IMAGE, sets * (kBuffers - kStorage)},
             {VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, sets * (kBindings - kBuffers)}}};
        VkDescriptorPoolCreateInfo pool{};
        pool.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO;
        pool.maxSets = sets;
        pool.poolSizeCount = static_cast<std::uint32_t>(sizes.size());
        pool.pPoolSizes = sizes.data();
        ok_ = set_layout_ != VK_NULL_HANDLE && layout_ != VK_NULL_HANDLE &&
              vk_ok(vkCreateDescriptorPool(gpu.device(), &pool, nullptr, &pool_),
                    "vkCreateDescriptorPool (clouds weather)");
    }
    ~WeatherKit() {
        // The last frames may still use them.
        gpu_.defer([device = gpu_.device(), pipes = std::move(pipes_), layout = layout_,
                    set_layout = set_layout_, pool = pool_] {
            for (const auto& [name, pipe] : pipes) {
                vkDestroyPipeline(device, pipe, nullptr);
            }
            vkDestroyPipelineLayout(device, layout, nullptr);
            vkDestroyDescriptorSetLayout(device, set_layout, nullptr);
            vkDestroyDescriptorPool(device, pool, nullptr);
        });
    }
    WeatherKit(const WeatherKit&) = delete;
    WeatherKit& operator=(const WeatherKit&) = delete;
    WeatherKit(WeatherKit&&) = delete;
    WeatherKit& operator=(WeatherKit&&) = delete;

    // False once anything could not be made.
    [[nodiscard]] bool ok() const noexcept { return ok_; }

    [[nodiscard]] VkDescriptorSet set(
        std::initializer_list<Bound> images,
        std::initializer_list<std::pair<std::uint32_t, const Buffer*>> buffers = {}) {
        VkDescriptorSetAllocateInfo info{};
        info.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO;
        info.descriptorPool = pool_;
        info.descriptorSetCount = 1;
        info.pSetLayouts = &set_layout_;
        VkDescriptorSet set = VK_NULL_HANDLE;
        if (!ok_ || !vk_ok(vkAllocateDescriptorSets(gpu_.device(), &info, &set),
                           "vkAllocateDescriptorSets (clouds weather)")) {
            ok_ = false;
            return VK_NULL_HANDLE;
        }
        write(set, images, buffers);
        return set;
    }
    void write(VkDescriptorSet set, std::initializer_list<Bound> images,
               std::initializer_list<std::pair<std::uint32_t, const Buffer*>> buffers = {}) {
        DescriptorWriter writer;
        for (const Bound& b : images) {
            if (b.binding < kStorage) {
                writer.image(b.binding, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, b.view, b.layout,
                             sampler_);
            } else {
                writer.image(b.binding, VK_DESCRIPTOR_TYPE_STORAGE_IMAGE, b.view, kGeneral);
            }
        }
        for (const auto& [binding, buffer] : buffers) {
            writer.buffer(binding, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, *buffer);
        }
        writer.write(gpu_.device(), set);
    }

    [[nodiscard]] Image image(const ImageDesc& desc, std::string_view name) {
        Image image = gpu_.create_image(desc, name);
        ok_ = ok_ && image.image != VK_NULL_HANDLE;
        return image;
    }

    // What clouds are like from place to place, for clouds_weather_store.comp.
    [[nodiscard]] Image map(const std::vector<clouds::Place>& places) {
        static_assert(sizeof(clouds::Place) == 4 * sizeof(float) &&
                      clouds::kPlaces == VIPER_PLACES);
        ImageDesc desc;
        desc.format = VK_FORMAT_R32G32B32A32_SFLOAT;
        desc.extent = {clouds::kPlaces, clouds::kPlaces, 1};
        desc.usage = VK_IMAGE_USAGE_SAMPLED_BIT | VK_IMAGE_USAGE_TRANSFER_DST_BIT;
        Image made = image(desc, "weather places");
        const VkDeviceSize bytes = places.size() * sizeof(clouds::Place);
        Buffer staging =
            gpu_.create_buffer(bytes, VK_BUFFER_USAGE_TRANSFER_SRC_BIT, true, "weather places");
        ok_ = ok_ && staging.mapped != nullptr;
        if (ok_) {
            std::memcpy(staging.mapped, places.data(), bytes);
            gpu_.submit_now([&](VkCommandBuffer cmd) {
                transition(cmd, made, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL,
                           VK_PIPELINE_STAGE_2_COPY_BIT, VK_ACCESS_2_TRANSFER_WRITE_BIT);
                VkBufferImageCopy copy{};
                copy.imageSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 0, 1};
                copy.imageExtent = made.extent;
                vkCmdCopyBufferToImage(cmd, staging.buffer, made.image,
                                       VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, 1, &copy);
                transition(cmd, made, kRead, VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
                           VK_ACCESS_2_SHADER_SAMPLED_READ_BIT);
            });
        }
        gpu_.destroy(staging);
        return made;
    }

    template <typename Push>
    void run(VkCommandBuffer cmd, const std::string& shader, VkDescriptorSet set, const Push& push,
             std::array<std::uint32_t, 3> size) {
        static_assert(sizeof(Push) <= sizeof(gpu::WeatherPush));
        auto it = pipes_.find(shader);
        if (it == pipes_.end()) {
            it = pipes_.emplace(shader, create_compute_pipeline(gpu_, shader, layout_)).first;
            ok_ = ok_ && it->second != VK_NULL_HANDLE;
        }
        if (!ok_) {
            return;
        }
        vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, it->second);
        vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, layout_, 0, 1, &set, 0,
                                nullptr);
        vkCmdPushConstants(cmd, layout_, VK_SHADER_STAGE_ALL, 0, sizeof(push), &push);
        vkCmdDispatch(cmd, size[0], size[1], size[2]);
        in_turn(cmd);
    }

private:
    Gpu& gpu_;
    VkSampler sampler_;
    bool ok_ = false;
    VkDescriptorSetLayout set_layout_ = VK_NULL_HANDLE;
    VkPipelineLayout layout_ = VK_NULL_HANDLE;
    VkDescriptorPool pool_ = VK_NULL_HANDLE;
    std::map<std::string, VkPipeline> pipes_;
};

bool CloudsWeather::stir(WeatherKit& kit, const clouds::Weather& weather) {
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
                    fill_mips(cmd, field);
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
        height_ = static_cast<float>(top) * box.layer_m() - VIPER_WEATHER_FIELD_FLOOR_M;
        height_ += height_ > box.split ? box.gap : 0.0F;
        ok = height_ > 0.0F && look_around(kit, occupied);
    }
    g.destroy_later(field_top);
    g.destroy(places);
    g.destroy(occupied);
    g.destroy(columns);
    g.destroy(highest);
    return ok;
}

bool CloudsWeather::look_around(WeatherKit& kit, const Image& occupied) {
    Gpu& g = ctx_.gpu();
    noise = kit.image(
        volume(shapes_ ? VK_FORMAT_R8G8B8A8_UNORM : VK_FORMAT_R8_UNORM, VIPER_WEATHER_NOISE_SIZE,
               VIPER_WEATHER_NOISE_SIZE, VIPER_WEATHER_NOISE_LEVELS),
        "weather noise");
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
    VkImageView noise_top = VK_NULL_HANDLE;
    VkImageView soft_top = VK_NULL_HANDLE;
    if (kit.ok()) {
        noise_top = g.create_view(noise, VK_IMAGE_VIEW_TYPE_3D, 0, 1);
        soft_top = g.create_view(soft, VK_IMAGE_VIEW_TYPE_3D, 0, 1);
        const VkDescriptorSet soft_set =
            kit.set({{0, field.view}, {6, soft_top}, {8, occupied.view}});
        const VkDescriptorSet noise_set = kit.set({{6, noise_top}});
        const std::array<VkDescriptorSet, 2> clear_sets{
            kit.set({{0, occupied.view}, {8, way.view}, {9, clear.view}}),
            kit.set({{0, way.view}, {8, occupied.view}, {9, clear.view}})};
        const VkDescriptorSet open_set = kit.set({{0, field.view}, {6, open.view}});
        gpu::WeatherPush push{};
        push.crowded = shapes_ ? 1.0F : 0.0F;
        push.air = {air_[0], air_[1], air_[2], air_[3]};
        g.submit_now([&](VkCommandBuffer cmd) {
            for (Image* i : {&noise, &clear, &soft, &open, &sun, &way}) {
                transition(cmd, *i, kGeneral, VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT,
                           VK_ACCESS_2_MEMORY_WRITE_BIT);
            }
            constexpr std::uint32_t kNoise = VIPER_WEATHER_NOISE_SIZE / 8;
            kit.run(cmd, shapes_ ? "clouds_weather_noise.comp+SHAPES" : "clouds_weather_noise.comp",
                    noise_set, push, {kNoise, kNoise, kNoise});
            fill_mips(cmd, noise);
            kit.run(cmd, "clouds_weather_soft.comp", soft_set, push,
                    {VIPER_WEATHER_SOFT_SIZE / 8, VIPER_WEATHER_SOFT_SIZE / 8,
                     VIPER_WEATHER_SOFT_LAYERS / 8});
            fill_mips(cmd, soft);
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
            for (Image* i : {&field, &noise, &clear, &soft, &open}) {
                transition(cmd, *i, kRead,
                           VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT |
                               VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
                           VK_ACCESS_2_SHADER_SAMPLED_READ_BIT);
            }
        });
    }
    g.destroy_later(noise_top);
    g.destroy_later(soft_top);
    g.destroy(way);
    return kit.ok();
}

bool CloudsWeather::veil(WeatherKit& kit, const clouds::Weather& weather) {
    Gpu& g = ctx_.gpu();
    const std::array<clouds::Veil, VIPER_VEILS> all = clouds::veils(weather);
    const bool any =
        std::any_of(all.begin(), all.end(), [](const auto& v) { return v.cover > 0.0F; });
    ImageDesc desc;
    desc.format = VK_FORMAT_R16_SFLOAT;
    // Without any there is nothing to read, only something to bind.
    const std::uint32_t side = any ? VIPER_VEIL_SIZE : 8;
    desc.extent = {side, side, 1};
    desc.usage = VK_IMAGE_USAGE_STORAGE_BIT;
    Image heads;
    if (any) {
        desc.usage |= VK_IMAGE_USAGE_SAMPLED_BIT;
        desc.mips = 3;
        desc.usage |= VK_IMAGE_USAGE_TRANSFER_SRC_BIT | VK_IMAGE_USAGE_TRANSFER_DST_BIT;
        heads = kit.image(desc, "weather veil heads");
    }
    desc.mips = any ? 10 : 1;
    desc.layers = VIPER_VEILS;
    desc.view_type = VK_IMAGE_VIEW_TYPE_2D_ARRAY;
    desc.usage = VK_IMAGE_USAGE_SAMPLED_BIT | VK_IMAGE_USAGE_STORAGE_BIT |
                 VK_IMAGE_USAGE_TRANSFER_SRC_BIT | VK_IMAGE_USAGE_TRANSFER_DST_BIT;
    veils = kit.image(desc, "weather veils");
    if (!kit.ok()) {
        g.destroy(heads);
        return false;
    }
    std::vector<VkImageView> views;
    const auto view = [&](const Image& image, std::uint32_t layer) {
        views.push_back(g.create_view(image, VK_IMAGE_VIEW_TYPE_2D, layer, 1));
        return views.back();
    };
    g.submit_now([&](VkCommandBuffer cmd) {
        transition(cmd, veils, kGeneral, VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT,
                   VK_ACCESS_2_MEMORY_WRITE_BIT);
        if (any) {
            transition(cmd, heads, kGeneral, VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT,
                       VK_ACCESS_2_MEMORY_WRITE_BIT);
        }
    });
    constexpr std::uint32_t kGroups = VIPER_VEIL_SIZE / 8;
    for (std::uint32_t i = 0; i < VIPER_VEILS; ++i) {
        const clouds::Veil& v = all[i];
        veil_numbers_[i] = {v.height, v.thick, v.cover > 0.0F ? v.deep : 0.0F, v.halo};
        if (v.cover <= 0.0F) {
            continue;
        }
        gpu::VeilPush push{};
        push.kind = static_cast<int>(i);
        push.seed = static_cast<int>(weather.seed * 1000U + 100U * i);
        push.cover = v.cover;
        push.bend = v.bend;
        push.trail = v.trail_m / VIPER_CLOUDS_MAP_M;
        push.hook = v.hook;
        push.head = v.head;
        push.gain = v.gain;
        const VkDescriptorSet form = kit.set({{7, view(heads, 0)}});
        const VkDescriptorSet trail = kit.set({{0, heads.view}, {7, view(veils, i)}});
        g.submit_now([&](VkCommandBuffer cmd) {
            kit.run(cmd, "clouds_veil.comp+HEADS", form, push, {kGroups, kGroups, 1});
            fill_mips(cmd, heads);
        });
        g.submit_now([&](VkCommandBuffer cmd) {
            kit.run(cmd, "clouds_veil.comp", trail, push, {kGroups, kGroups, 1});
        });
    }
    g.submit_now([&](VkCommandBuffer cmd) {
        if (any) {
            fill_mips(cmd, veils);
        }
        transition(cmd, veils, kRead,
                   VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT | VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
                   VK_ACCESS_2_SHADER_SAMPLED_READ_BIT);
    });
    for (VkImageView& v : views) {
        g.destroy_later(v);
    }
    g.destroy(heads);
    return kit.ok();
}

CloudsWeather::CloudsWeather(RenderContext& ctx, const clouds::Weather& weather, VkSampler across)
    : ctx_(ctx), across_(across) {
    Gpu& g = ctx_.gpu();
    bool made = false;
    {
        WeatherKit kit(g, across_, 32);
        made = stir(kit, weather) && veil(kit, weather);
    }
    if (!made) {
        VIPER_LOG_ERROR("render", "clouds: the weather could not be made, or has no cloud");
        return;
    }
    light_ = std::make_unique<WeatherKit>(g, across_, 3);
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
                   weather.name, weather.cover, weather.depth, height_);
}

CloudsWeather::~CloudsWeather() {
    for (Image* i : {&field, &noise, &clear, &soft, &open, &sun, &veils}) {
        ctx_.gpu().destroy_later(*i);
    }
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
