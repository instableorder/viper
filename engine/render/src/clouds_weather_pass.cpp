#include "clouds_weather_pass.hpp"

#include "clouds_lab.hpp"
#include "shader_types.hpp"

#include <viper/core/log.hpp>
#include <viper/platform/platform.hpp>

#include <algorithm>
#include <array>
#include <cstring>
#include <map>
#include <memory>
#include <string>
#include <utility>
#include <vector>

namespace viper::render {

namespace {

constexpr VkImageLayout kGeneral = VK_IMAGE_LAYOUT_GENERAL;
constexpr VkImageLayout kRead = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
constexpr std::uint32_t kStorage = 6;  // the bindings from here on are storage images
constexpr std::uint32_t kBuffers = 10;
constexpr std::uint32_t kFieldMips = 6;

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
        r.srcSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, mip - 1, 0, 1};
        r.dstSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, mip, 0, 1};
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
        for (std::uint32_t b = 0; b < 12; ++b) {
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
             {VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, sets * 2}}};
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

    void run(VkCommandBuffer cmd, const std::string& shader, VkDescriptorSet set,
             const gpu::WeatherPush& push, std::array<std::uint32_t, 3> size) {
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

namespace {

// Air in cells of one size, and what it takes to move it on.
class Air {
public:
    Air(Gpu& gpu, WeatherKit& kit, int cells, int layers, const clouds::Weather& weather)
        : gpu_(gpu),
          kit_(kit),
          cells_(static_cast<std::uint32_t>(cells)),
          layers_(static_cast<std::uint32_t>(layers)) {
        cell_m = VIPER_WEATHER_TILE_M / static_cast<float>(cells);
        const std::vector<float4> at_rest = clouds::resting_air(weather, cell_m, layers);
        rest = gpu.create_buffer(at_rest.size() * sizeof(float4),
                                 VK_BUFFER_USAGE_STORAGE_BUFFER_BIT, true, "weather resting air");
        if (rest.mapped != nullptr) {
            std::memcpy(rest.mapped, at_rest.data(), at_rest.size() * sizeof(float4));
        }
        for (std::size_t i = 0; i < 3; ++i) {
            speed[i] =
                kit.image(volume(VK_FORMAT_R16G16B16A16_SFLOAT, cells, layers), "weather speed");
            air[i] = kit.image(volume(VK_FORMAT_R16G16_SFLOAT, cells, layers), "weather air");
        }
        wind = kit.image(volume(VK_FORMAT_R16G16B16A16_SFLOAT, cells, layers), "weather wind");
        for (int n = cells, l = layers;; n /= 2, l /= 2) {
            Grid grid;
            grid.cells = static_cast<std::uint32_t>(n);
            grid.layers = static_cast<std::uint32_t>(l);
            grid.pressure = kit.image(volume(VK_FORMAT_R32_SFLOAT, n, l), "weather pressure");
            grid.piled = kit.image(volume(VK_FORMAT_R32_SFLOAT, n, l), "weather piled up");
            grids_.push_back(std::move(grid));
            if (l % 2 != 0 || n <= 32) {
                break;
            }
        }
        if (!ok()) {
            return;
        }
        gpu.submit_now([&](VkCommandBuffer cmd) {
            const auto ready = [&](Image& i) {
                transition(cmd, i, kGeneral, VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT,
                           VK_ACCESS_2_MEMORY_WRITE_BIT);
                const VkClearColorValue none{};
                const VkImageSubresourceRange all{VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};
                vkCmdClearColorImage(cmd, i.image, kGeneral, &none, 1, &all);
            };
            for (std::size_t i = 0; i < 3; ++i) {
                ready(speed[i]);
                ready(air[i]);
            }
            ready(wind);
            for (Grid& grid : grids_) {
                ready(grid.pressure);
                ready(grid.piled);
            }
        });
        for (std::size_t i = 0; i < 2; ++i) {
            wind_[i] = kit.set({{0, speed[i].view}, {6, wind.view}});
            carry_[i] = kit.set({{0, speed[i].view},
                                 {1, air[i].view},
                                 {2, wind.view},
                                 {6, speed[2].view},
                                 {7, air[2].view}},
                                {{10, &rest}});
            back_[i] = kit.set({{0, speed[i].view},
                                {1, air[i].view},
                                {2, wind.view},
                                {3, speed[2].view},
                                {4, air[2].view},
                                {6, speed[1 - i].view},
                                {7, air[1 - i].view}},
                               {{10, &rest}});
            gather_[i] = kit.set({{0, speed[i].view}, {8, grids_[0].piled.view}});
            push_[i] = kit.set({{6, speed[i].view}, {7, grids_[0].pressure.view}});
        }
        for (std::size_t i = 0; i < grids_.size(); ++i) {
            Grid& g = grids_[i];
            const bool last = i + 1 == grids_.size();
            g.set = last ? kit.set({{1, g.piled.view}, {7, g.pressure.view}})
                         : kit.set({{1, g.piled.view},
                                    {2, grids_[i + 1].pressure.view},
                                    {7, g.pressure.view},
                                    {8, grids_[i + 1].piled.view},
                                    {9, grids_[i + 1].pressure.view}});
        }
    }
    ~Air() {
        for (std::size_t i = 0; i < 3; ++i) {
            gpu_.destroy(speed[i]);
            gpu_.destroy(air[i]);
        }
        gpu_.destroy(wind);
        for (Grid& grid : grids_) {
            gpu_.destroy(grid.pressure);
            gpu_.destroy(grid.piled);
        }
        gpu_.destroy(rest);
    }
    Air(const Air&) = delete;
    Air& operator=(const Air&) = delete;
    Air(Air&&) = delete;
    Air& operator=(Air&&) = delete;

    [[nodiscard]] bool ok() const noexcept { return kit_.ok() && rest.mapped != nullptr; }

    void run(gpu::WeatherPush push, int steps) {
        push.cell_m = cell_m;
        // In pieces: one long piece of work would hold up everything else that is drawn.
        constexpr int kAtOnce = 12;
        for (int from = 0; from < steps && ok(); from += kAtOnce) {
            gpu_.submit_now([&](VkCommandBuffer cmd) {
                for (int i = from; i < std::min(from + kAtOnce, steps); ++i) {
                    step(cmd, push, i == 0 ? 4 : 1);
                }
            });
        }
    }

    // speed[0] and air[0] hold the air now, the others are for the way.
    std::array<Image, 3> speed;
    std::array<Image, 3> air;
    Image wind;
    Buffer rest;
    float cell_m = 0.0F;

    [[nodiscard]] std::array<std::uint32_t, 3> all() const noexcept {
        return {groups(cells_), groups(cells_), groups(layers_)};
    }
    // The velocities in the cells' middles.
    void blow(VkCommandBuffer cmd, const gpu::WeatherPush& push) {
        kit_.run(cmd, "clouds_weather_wind.comp", wind_[now_], push, all());
    }
    [[nodiscard]] std::size_t now() const noexcept { return now_; }

private:
    struct Grid {
        std::uint32_t cells = 0;
        std::uint32_t layers = 0;
        Image pressure;
        Image piled;
        VkDescriptorSet set = VK_NULL_HANDLE;
    };

    void step(VkCommandBuffer cmd, const gpu::WeatherPush& push, int rounds) {
        blow(cmd, push);
        kit_.run(cmd, "clouds_weather_carry.comp", carry_[now_], push, all());
        kit_.run(cmd, "clouds_weather_carry.comp+BACK", back_[now_], push, all());
        now_ = 1 - now_;
        kit_.run(cmd, "clouds_weather_press.comp+GATHER", gather_[now_], push, all());
        for (int i = 0; i < rounds; ++i) {
            press(cmd, push);
        }
        kit_.run(cmd, "clouds_weather_press.comp+PUSH", push_[now_], push, all());
    }

    void press(VkCommandBuffer cmd, gpu::WeatherPush push) {
        const auto over = [](const Grid& g, std::uint32_t each = 8) {
            return std::array<std::uint32_t, 3>{groups(g.cells), groups(g.cells),
                                                groups(g.layers, each)};
        };
        const auto ease = [&](const Grid& g, int times) {
            for (int i = 0; i < 2 * times; ++i) {
                push.odd = i % 2;
                kit_.run(cmd, "clouds_weather_press.comp+EASE", g.set, push,
                         {groups(g.cells, 16), groups(g.cells), groups(g.layers)});
            }
        };
        for (std::size_t i = 0; i + 1 < grids_.size(); ++i) {
            ease(grids_[i], 1);
            kit_.run(cmd, "clouds_weather_press.comp+COARSEN", grids_[i].set, push,
                     over(grids_[i + 1], 4));
        }
        ease(grids_.back(), 20);
        for (std::size_t i = grids_.size() - 1; i-- > 0;) {
            kit_.run(cmd, "clouds_weather_press.comp+CORRECT", grids_[i].set, push,
                     over(grids_[i]));
            ease(grids_[i], 1);
        }
    }

    Gpu& gpu_;
    WeatherKit& kit_;
    std::uint32_t cells_;
    std::uint32_t layers_;
    std::size_t now_ = 0;
    std::vector<Grid> grids_;
    std::array<VkDescriptorSet, 2> wind_{};
    std::array<VkDescriptorSet, 2> carry_{};
    std::array<VkDescriptorSet, 2> back_{};
    std::array<VkDescriptorSet, 2> gather_{};
    std::array<VkDescriptorSet, 2> push_{};
};

// Of the high banks, above that of the low clouds (m).
float bank_base(const clouds::Weather& weather) {
    // Several of them have to find room under the top of the field.
    return std::max(1.35F * weather.depth, weather.levels > 1 ? 650.0F : 1000.0F);
}
constexpr float kBankGapM = 560.0F;

double seconds() {
    return static_cast<double>(platform::monotonic_ns()) * 1e-9;
}

}  // namespace

bool CloudsWeather::grow(WeatherKit& kit, const clouds::Weather& weather, Image& water) {
    Gpu& g = ctx_.gpu();
    const std::vector<float4> map = clouds::weather_map(weather);
    Image map_image;
    ImageDesc map_desc = volume(VK_FORMAT_R32G32B32A32_SFLOAT, VIPER_WEATHER_MAP_SIZE, 1);
    map_desc.usage = VK_IMAGE_USAGE_SAMPLED_BIT | VK_IMAGE_USAGE_TRANSFER_DST_BIT;
    if (!upload_cloud_image(
            g, map_image, map_desc, sizeof(float4),
            {reinterpret_cast<const std::uint8_t*>(map.data()), map.size() * sizeof(float4)},
            "weather map")) {
        return false;
    }
    gpu::WeatherPush push{};
    push.stir = 0.25F;
    push.growth = weather.growth;
    push.bulge = 0.3F;
    push.gusts = 0.4F;
    push.mixing = 0.07F;
    push.held = 0.5F;
    push.shear = weather.wind * 1e-3F;
    push.bank_m = bank_base(weather);
    push.gap_m = kBankGapM;
    push.levels = weather.levels;
    push.heat = 0.03F * weather.growth;
    push.vapour = 0.02F * weather.growth;
    push.seed = static_cast<int>(weather.seed);

    // Most of the time in coarse cells: large shapes take long to form but not many cells. Then the
    // heads get theirs in finer ones.
    const float coarse_s = 420.0F + 600.0F * weather.growth;
    constexpr float kFineS = 240.0F;
    auto coarse =
        std::make_unique<Air>(g, kit, VIPER_WEATHER_CELLS / 2, VIPER_WEATHER_LAYERS / 2, weather);
    if (coarse->ok()) {
        push.cell_m = coarse->cell_m;
        const VkDescriptorSet paint = kit.set(
            {{0, map_image.view, kRead}, {6, coarse->speed[0].view}, {7, coarse->air[0].view}},
            {{10, &coarse->rest}});
        g.submit_now([&](VkCommandBuffer cmd) {
            kit.run(cmd, "clouds_weather_paint.comp", paint, push, coarse->all());
        });
        push.step_s = 12.0F;
        coarse->run(push, static_cast<int>(coarse_s / push.step_s));
    }
    Air fine(g, kit, VIPER_WEATHER_CELLS, VIPER_WEATHER_LAYERS, weather);
    if (fine.ok()) {
        push.cell_m = fine.cell_m;
        const VkDescriptorSet finer = kit.set({{0, coarse->speed[coarse->now()].view},
                                               {1, coarse->air[coarse->now()].view},
                                               {6, fine.speed[0].view},
                                               {7, fine.air[0].view}},
                                              {{10, &fine.rest}});
        g.submit_now([&](VkCommandBuffer cmd) {
            kit.run(cmd, "clouds_weather_finer.comp", finer, push, fine.all());
        });
        coarse.reset();
        push.step_s = 6.0F;
        fine.run(push, static_cast<int>(kFineS / push.step_s));
        water =
            kit.image(volume(VK_FORMAT_R16G16_SFLOAT, VIPER_WEATHER_CELLS, VIPER_WEATHER_LAYERS),
                      "weather water");
        const VkDescriptorSet left =
            kit.set({{1, fine.air[fine.now()].view}, {2, fine.wind.view}, {7, water.view}},
                    {{10, &fine.rest}});
        g.submit_now([&](VkCommandBuffer cmd) {
            transition(cmd, water, kGeneral, VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
                       VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT);
            fine.blow(cmd, push);
            kit.run(cmd, "clouds_weather_water.comp", left, push, fine.all());
        });
    }
    g.destroy(map_image);
    return kit.ok();
}

bool CloudsWeather::lay(const clouds::Weather& weather, Image& maps) {
    const std::vector<float4> all = clouds::layer_maps(weather);
    ImageDesc desc = volume(VK_FORMAT_R32G32B32A32_SFLOAT, VIPER_WEATHER_LAYER_MAP_SIZE,
                            clouds::layer_count(weather));
    desc.usage = VK_IMAGE_USAGE_SAMPLED_BIT | VK_IMAGE_USAGE_TRANSFER_DST_BIT;
    return upload_cloud_image(
        ctx_.gpu(), maps, desc, sizeof(float4),
        {reinterpret_cast<const std::uint8_t*>(all.data()), all.size() * sizeof(float4)},
        "weather layers");
}

bool CloudsWeather::measure(WeatherKit& kit, const clouds::Weather& weather, const Image& water,
                            Image& distances) {
    Gpu& g = ctx_.gpu();
    std::array<Image, 2> nearest;
    for (Image& n : nearest) {
        n = kit.image(
            volume(VK_FORMAT_R16G16B16A16_SFLOAT, VIPER_WEATHER_CELLS, VIPER_WEATHER_LAYERS),
            "weather nearest surface");
    }
    distances =
        kit.image(volume(VK_FORMAT_R16G16_SFLOAT, VIPER_WEATHER_CELLS, VIPER_WEATHER_LAYERS),
                  "weather distances");
    if (kit.ok()) {
        const std::array<VkDescriptorSet, 2> sets{
            kit.set(
                {{0, water.view}, {1, nearest[1].view}, {6, nearest[0].view}, {7, distances.view}}),
            kit.set({{0, water.view},
                     {1, nearest[0].view},
                     {6, nearest[1].view},
                     {7, distances.view}})};
        g.submit_now([&](VkCommandBuffer cmd) {
            for (Image* i : {&nearest[0], &nearest[1], &distances}) {
                transition(cmd, *i, kGeneral, VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
                           VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT);
            }
            gpu::WeatherPush push{};
            push.cell_m = VIPER_WEATHER_TILE_M / static_cast<float>(VIPER_WEATHER_CELLS);
            const std::array<std::uint32_t, 3> all{VIPER_WEATHER_CELLS / 8, VIPER_WEATHER_CELLS / 8,
                                                   VIPER_WEATHER_LAYERS / 8};
            kit.run(cmd, "clouds_weather_surface.comp+SEED", sets[0], push, all);
            std::size_t to = 1;
            // As far as distances are stored, and combed: 15 cells.
            for (push.jump = 8; push.jump > 0; push.jump /= 2) {
                kit.run(cmd, "clouds_weather_surface.comp", sets[to], push, all);
                to = 1 - to;
            }
        });
    }
    for (Image& n : nearest) {
        g.destroy(n);
    }
    return kit.ok() && comb(kit, weather, distances);
}

bool CloudsWeather::comb(WeatherKit& kit, const clouds::Weather& weather, Image& distances) {
    Gpu& g = ctx_.gpu();
    Image between =
        kit.image(volume(VK_FORMAT_R16G16_SFLOAT, VIPER_WEATHER_CELLS, VIPER_WEATHER_LAYERS),
                  "weather combed");
    if (kit.ok()) {
        const std::array<VkDescriptorSet, 2> sets{
            kit.set({{0, distances.view}, {7, between.view}}),
            kit.set({{0, between.view}, {7, distances.view}})};
        gpu::WeatherPush push{};
        push.cell_m = VIPER_WEATHER_TILE_M / static_cast<float>(VIPER_WEATHER_CELLS);
        push.growth = weather.growth;
        push.seed = static_cast<int>(weather.seed);
        push.comb_m = 220.0F;
        g.submit_now([&](VkCommandBuffer cmd) {
            transition(cmd, between, kGeneral, VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
                       VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT);
            for (push.axis = 0; push.axis < 2; ++push.axis) {
                kit.run(
                    cmd, "clouds_weather_comb.comp", sets[static_cast<std::size_t>(push.axis)],
                    push,
                    {VIPER_WEATHER_CELLS / 8, VIPER_WEATHER_CELLS / 8, VIPER_WEATHER_LAYERS / 8});
            }
        });
    }
    g.destroy(between);
    return kit.ok();
}

bool CloudsWeather::store(WeatherKit& kit, const clouds::Weather& weather, const Image& from) {
    Gpu& g = ctx_.gpu();
    field = kit.image(volume(VK_FORMAT_R8G8_UNORM, VIPER_WEATHER_FIELD_SIZE,
                             VIPER_WEATHER_FIELD_LAYERS, kFieldMips),
                      "weather field");
    noise = kit.image(volume(VK_FORMAT_R8G8B8A8_UNORM, VIPER_WEATHER_NOISE_SIZE,
                             VIPER_WEATHER_NOISE_SIZE, VIPER_WEATHER_NOISE_LEVELS),
                      "weather noise");
    clear =
        kit.image(volume(VK_FORMAT_R8_UNORM, VIPER_WEATHER_CLEAR_SIZE, VIPER_WEATHER_CLEAR_LAYERS),
                  "weather clear air");
    open = kit.image(
        volume(VK_FORMAT_R8G8_UNORM, VIPER_WEATHER_LIGHT_SIZE, VIPER_WEATHER_LIGHT_LAYERS),
        "weather openness");
    sun = kit.image(
        volume(VK_FORMAT_R16G16_SFLOAT, VIPER_WEATHER_LIGHT_SIZE, VIPER_WEATHER_LIGHT_LAYERS),
        "weather sun");
    std::array<Image, 2> ways;
    for (Image& w : ways) {
        w = kit.image(
            volume(VK_FORMAT_R32_SFLOAT, VIPER_WEATHER_CLEAR_SIZE, VIPER_WEATHER_CLEAR_LAYERS),
            "weather ways");
    }
    Buffer highest = g.create_buffer(16, VK_BUFFER_USAGE_STORAGE_BUFFER_BIT, true, "weather top");
    VkImageView field_top = VK_NULL_HANDLE;
    VkImageView noise_top = VK_NULL_HANDLE;
    if (kit.ok() && highest.mapped != nullptr) {
        std::memset(highest.mapped, 0, 16);
        field_top = g.create_view(field, VK_IMAGE_VIEW_TYPE_3D, 0, 1);
        noise_top = g.create_view(noise, VK_IMAGE_VIEW_TYPE_3D, 0, 1);
        const VkDescriptorSet noise_set = kit.set({{6, noise_top}});
        const VkDescriptorSet field_set = kit.set(
            {{0, from.view, from.layout}, {6, field_top}, {8, ways[0].view}}, {{11, &highest}});
        const std::array<VkDescriptorSet, 2> clear_sets{
            kit.set({{0, ways[0].view}, {8, ways[1].view}, {9, clear.view}}),
            kit.set({{0, ways[1].view}, {8, ways[0].view}, {9, clear.view}})};
        const VkDescriptorSet open_set = kit.set({{0, field.view}, {6, open.view}});
        gpu::WeatherPush push{};
        push.cell_m = VIPER_WEATHER_TILE_M / static_cast<float>(VIPER_WEATHER_CELLS);
        push.knobs = 0.65F;
        push.depth_m = weather.depth;
        push.bank_m = weather.banks > 0.0F ? bank_base(weather) : 0.0F;
        push.gap_m = kBankGapM;
        push.levels = weather.levels;
        push.around_m = 350.0F;
        push.growth = weather.growth;
        push.seed = static_cast<int>(weather.seed);
        push.least_lumps = 0.12F;
        g.submit_now([&](VkCommandBuffer cmd) {
            for (Image* i : {&field, &noise, &clear, &open, &sun, &ways[0], &ways[1]}) {
                transition(cmd, *i, kGeneral, VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT,
                           VK_ACCESS_2_MEMORY_WRITE_BIT);
            }
            const VkClearColorValue none{};
            const VkImageSubresourceRange all{VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};
            vkCmdClearColorImage(cmd, ways[0].image, kGeneral, &none, 1, &all);
            memory_barrier(cmd, VK_PIPELINE_STAGE_2_CLEAR_BIT, VK_ACCESS_2_TRANSFER_WRITE_BIT,
                           VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
                           VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT);
            constexpr std::uint32_t kNoise = VIPER_WEATHER_NOISE_SIZE / 8;
            kit.run(cmd, "clouds_weather_noise.comp", noise_set, push, {kNoise, kNoise, kNoise});
            fill_mips(cmd, noise);
            kit.run(cmd, weather.still ? "clouds_weather_layers.comp" : "clouds_weather_field.comp",
                    field_set, push,
                    {VIPER_WEATHER_FIELD_SIZE / 8, VIPER_WEATHER_FIELD_SIZE / 8,
                     VIPER_WEATHER_FIELD_LAYERS / 8});
            fill_mips(cmd, field);
        });
        g.submit_now([&](VkCommandBuffer cmd) {
            for (push.axis = 0; push.axis < 3; ++push.axis) {
                kit.run(cmd, "clouds_weather_clear.comp",
                        clear_sets[static_cast<std::size_t>(push.axis % 2)], push,
                        {VIPER_WEATHER_CLEAR_SIZE / 8, VIPER_WEATHER_CLEAR_SIZE / 8,
                         VIPER_WEATHER_CLEAR_LAYERS / 4});
            }
            kit.run(cmd, "clouds_weather_open.comp", open_set, push,
                    {VIPER_WEATHER_LIGHT_SIZE / 8, VIPER_WEATHER_LIGHT_SIZE / 8,
                     VIPER_WEATHER_LIGHT_LAYERS / 8});
            for (Image* i : {&field, &noise, &clear, &open}) {
                transition(cmd, *i, kRead,
                           VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT |
                               VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
                           VK_ACCESS_2_SHADER_SAMPLED_READ_BIT);
            }
        });
        std::uint32_t top = 0;
        std::memcpy(&top, highest.mapped, sizeof top);
        height_ = static_cast<float>(top) * (VIPER_WEATHER_FIELD_HIGH_M /
                                             static_cast<float>(VIPER_WEATHER_FIELD_LAYERS)) -
                  VIPER_WEATHER_FIELD_FLOOR_M;
    }
    g.destroy_later(field_top);
    g.destroy_later(noise_top);
    g.destroy(highest);
    for (Image& w : ways) {
        g.destroy(w);
    }
    return kit.ok() && height_ > 0.0F;
}

CloudsWeather::CloudsWeather(RenderContext& ctx, const clouds::Weather& weather, VkSampler across)
    : ctx_(ctx), across_(across) {
    Gpu& g = ctx_.gpu();
    const double begun = seconds();
    Image from;  // what the field is made of
    double grown = begun;
    bool made = false;
    {
        WeatherKit kit(g, across_, 64);
        if (weather.still) {
            made = lay(weather, from);
            grown = seconds();
        } else {
            Image water;
            made = grow(kit, weather, water);
            grown = seconds();
            made = made && measure(kit, weather, water, from);
            g.destroy(water);
        }
        made = made && store(kit, weather, from);
    }
    g.destroy(from);
    if (!made) {
        VIPER_LOG_ERROR("render", "clouds: the weather could not be simulated, or left no cloud");
        return;
    }
    light_ = std::make_unique<WeatherKit>(g, across_, 2);
    light_set_ = light_->set({{0, field.view, kRead}, {6, sun.view}});
    ground_set_ = light_->set({{0, field.view, kRead}});
    ok_ = light_->ok();
    VIPER_LOG_INFO(
        "render",
        "clouds: weather {} (cover {:.2f}, size {:.0f} m, depth {:.0f} m) grown in {:.2f} s, "
        "stored in {:.2f} s, tops up to {:.0f} m above the base",
        weather.name, weather.cover, weather.size, weather.depth, grown - begun, seconds() - grown,
        height_);
}

CloudsWeather::~CloudsWeather() {
    for (Image* i : {&field, &noise, &clear, &open, &sun}) {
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
    if (first == 0) {
        ctx.graph.add_pass("clouds light",
                           {{&field, Use::SampledCompute}, {&ground, Use::StorageWrite}},
                           [this, push](PassContext& c) {
                               constexpr std::uint32_t kGround = VIPER_CLOUDS_SUN_SIZE / 8;
                               light_->run(c.cmd, "clouds_weather_sun.comp+GROUND", ground_set_,
                                           push, {kGround, kGround, 1});
                           });
    }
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
}

}  // namespace viper::render
