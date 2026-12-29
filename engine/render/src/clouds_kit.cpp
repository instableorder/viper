#include "clouds_kit.hpp"

#include "shader_types.hpp"

#include <algorithm>
#include <cstring>

namespace viper::render {

namespace {

// What one shader has written the next one reads.
void in_turn(VkCommandBuffer cmd) {
    memory_barrier(cmd, VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
                   VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT, VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
                   VK_ACCESS_2_SHADER_SAMPLED_READ_BIT | VK_ACCESS_2_SHADER_STORAGE_READ_BIT |
                       VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT);
}

}  // namespace

CloudsKit::CloudsKit(Gpu& gpu, VkSampler sampler, std::uint32_t sets)
    : gpu_(gpu), sampler_(sampler) {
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

CloudsKit::~CloudsKit() {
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

ImageDesc CloudsKit::volume(VkFormat format, int size, int layers, std::uint32_t mips) {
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

Image CloudsKit::image(const ImageDesc& desc, std::string_view name) {
    Image made = gpu_.create_image(desc, name);
    ok_ = ok_ && made.image != VK_NULL_HANDLE;
    return made;
}

void CloudsKit::fill_mips(VkCommandBuffer cmd, const Image& image) {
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

VkDescriptorSet CloudsKit::set(Images images, Buffers buffers) {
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

void CloudsKit::write(VkDescriptorSet set, Images images, Buffers buffers) {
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

Image CloudsKit::map(const std::vector<clouds::Place>& places) {
    ImageDesc desc;
    desc.format = VK_FORMAT_R32G32B32A32_SFLOAT;
    desc.extent = {clouds::kPlaces, clouds::kPlaces, 1};
    desc.layers = kMapLayers;
    desc.view_type = VK_IMAGE_VIEW_TYPE_2D_ARRAY;
    desc.usage = VK_IMAGE_USAGE_SAMPLED_BIT | VK_IMAGE_USAGE_TRANSFER_DST_BIT;
    Image made = image(desc, "weather places");
    Buffer staging =
        gpu_.create_buffer(kMapBytes, VK_BUFFER_USAGE_TRANSFER_SRC_BIT, true, "weather places");
    ok_ = ok_ && staging.mapped != nullptr;
    if (ok_) {
        map_texels(places, staging.mapped);
        gpu_.submit_now([&](VkCommandBuffer cmd) {
            transition(cmd, made, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL,
                       VK_PIPELINE_STAGE_2_COPY_BIT, VK_ACCESS_2_TRANSFER_WRITE_BIT);
            copy_map(cmd, staging, made);
            transition(cmd, made, kRead, VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
                       VK_ACCESS_2_SHADER_SAMPLED_READ_BIT);
        });
    }
    gpu_.destroy(staging);
    return made;
}

void CloudsKit::map_texels(const std::vector<clouds::Place>& places, void* to) {
    static_assert(sizeof(clouds::Place) == std::size_t{4} * kMapLayers * sizeof(float) &&
                  clouds::kPlaces == VIPER_PLACES);
    // Four numbers in each layer.
    auto* const texels = static_cast<float*>(to);
    for (std::size_t i = 0; i < places.size(); ++i) {
        std::array<float, std::size_t{4} * kMapLayers> all{};
        std::memcpy(all.data(), &places[i], sizeof all);
        for (std::size_t layer = 0; layer < kMapLayers; ++layer) {
            std::memcpy(texels + 4 * (layer * places.size() + i), &all[4 * layer],
                        4 * sizeof(float));
        }
    }
}

void CloudsKit::copy_map(VkCommandBuffer cmd, const Buffer& from, const Image& to) {
    VkBufferImageCopy copy{};
    copy.imageSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 0, kMapLayers};
    copy.imageExtent = to.extent;
    vkCmdCopyBufferToImage(cmd, from.buffer, to.image, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, 1,
                           &copy);
}

CloudsKit::Stirred CloudsKit::stir(const clouds::Weather& weather, const clouds::Eddies& eddies,
                                   int size, const Image& before, gpu::WeatherPush& push) {
    push.cells = {VIPER_WEATHER_TILE_M / static_cast<float>(eddies.along),
                  VIPER_WEATHER_TILE_M / static_cast<float>(eddies.across), eddies.layer_m(),
                  eddies.low};
    push.eddy_m = eddies.wide;
    push.drawn = eddies.drawn;
    push.flat_m = eddies.flat;
    push.tall_m = eddies.tall;
    push.flat_middle = clouds::eddy_middle(eddies.layer_m(), eddies.flat);
    push.tall_middle = clouds::eddy_middle(eddies.layer_m(), eddies.tall);
    push.axis = size;
    const auto grid = [&](VkFormat format, std::string_view name) {
        ImageDesc d = volume(format, eddies.across, eddies.layers);
        d.extent.width = static_cast<std::uint32_t>(eddies.along);
        return image(d, name);
    };
    Stirred s;
    s.force = grid(VK_FORMAT_R16_SFLOAT, "weather force");
    s.water = grid(VK_FORMAT_R32_SFLOAT, "weather water");
    const std::vector<float4> still = clouds::eddy_air(weather, eddies);
    s.air = gpu_.create_buffer(still.size() * sizeof(float4), VK_BUFFER_USAGE_STORAGE_BUFFER_BIT,
                               true, "weather air");
    s.mean = gpu_.create_buffer(still.size() * sizeof(float), VK_BUFFER_USAGE_STORAGE_BUFFER_BIT,
                                false, "weather mean");
    ok_ = ok_ && s.air.mapped != nullptr && s.mean.buffer != VK_NULL_HANDLE;
    if (!ok_) {
        return s;
    }
    std::memcpy(s.air.mapped, still.data(), still.size() * sizeof(float4));
    const VkDescriptorSet with = set({{0, size == 0 ? s.water.view : before.view},
                                      {1, s.force.view},
                                      {6, s.water.view},
                                      {7, s.force.view}},
                                     {{10, &s.air}, {11, &s.mean}});
    s.groups = {groups(static_cast<std::uint32_t>(eddies.along)),
                groups(static_cast<std::uint32_t>(eddies.across)),
                groups(static_cast<std::uint32_t>(eddies.layers))};
    gpu_.submit_now([&](VkCommandBuffer cmd) {
        for (Image* made : {&s.force, &s.water}) {
            transition(cmd, *made, kGeneral, VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
                       VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT);
        }
    });
    run_in_pieces("clouds_weather_eddies.comp+FORCE", with, push, s.groups);
    gpu_.submit_now([&](VkCommandBuffer cmd) {
        run(cmd, "clouds_weather_eddies.comp+MEAN", with, push,
            {1, 1, static_cast<std::uint32_t>(eddies.layers)});
    });
    run_in_pieces("clouds_weather_eddies.comp", with, push, s.groups);
    push.before = {eddies.low, eddies.high - eddies.low, clouds::air_box(weather).ends, 0.0F};
    return s;
}

void CloudsKit::run_in_pieces(const std::string& shader, VkDescriptorSet set,
                              gpu::WeatherPush& push, const std::array<std::uint32_t, 3>& groups) {
    constexpr std::uint32_t kAtOnce = 4;
    for (std::uint32_t from = 0; from < groups[2]; from += kAtOnce) {
        push.first = static_cast<int>(from * 8);
        gpu_.submit_now([&](VkCommandBuffer cmd) {
            run(cmd, shader, set, push,
                {groups[0], groups[1], std::min(kAtOnce, groups[2] - from)});
        });
    }
    push.first = 0;
}

void CloudsKit::destroy(Stirred& stirred) {
    gpu_.destroy(stirred.water);
    gpu_.destroy(stirred.force);
    gpu_.destroy(stirred.air);
    gpu_.destroy(stirred.mean);
}

Image CloudsKit::small_eddies(bool shapes) {
    constexpr std::uint32_t kGroups = VIPER_WEATHER_NOISE_SIZE / 8;
    Image made = image(
        volume(shapes ? VK_FORMAT_R8G8B8A8_UNORM : VK_FORMAT_R8_UNORM, VIPER_WEATHER_NOISE_SIZE,
               VIPER_WEATHER_NOISE_SIZE, VIPER_WEATHER_NOISE_LEVELS),
        "weather noise");
    if (!ok_) {
        return made;
    }
    VkImageView top = gpu_.create_view(made, VK_IMAGE_VIEW_TYPE_3D, 0, 1);
    const VkDescriptorSet to = set({{6, top}});
    gpu_.submit_now([&](VkCommandBuffer cmd) {
        transition(cmd, made, kGeneral, VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
                   VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT);
        run(cmd, shapes ? "clouds_weather_noise.comp+SHAPES" : "clouds_weather_noise.comp", to,
            gpu::WeatherPush{}, {kGroups, kGroups, kGroups});
        fill_mips(cmd, made);
        transition(cmd, made, kRead,
                   VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT | VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
                   VK_ACCESS_2_SHADER_SAMPLED_READ_BIT);
    });
    gpu_.destroy_later(top);
    return made;
}

Image CloudsKit::veils(const clouds::Weather& weather,
                       std::array<std::array<float, 4>, VIPER_VEILS>& numbers) {
    Gpu& g = gpu_;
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
        heads = image(desc, "weather veil heads");
    }
    desc.mips = any ? 10 : 1;
    desc.layers = VIPER_VEILS;
    desc.view_type = VK_IMAGE_VIEW_TYPE_2D_ARRAY;
    desc.usage = VK_IMAGE_USAGE_SAMPLED_BIT | VK_IMAGE_USAGE_STORAGE_BIT |
                 VK_IMAGE_USAGE_TRANSFER_SRC_BIT | VK_IMAGE_USAGE_TRANSFER_DST_BIT;
    Image made = image(desc, "weather veils");
    if (!ok_) {
        g.destroy(heads);
        return made;
    }
    std::vector<VkImageView> views;
    const auto view = [&](const Image& of, std::uint32_t layer) {
        views.push_back(g.create_view(of, VK_IMAGE_VIEW_TYPE_2D, layer, 1));
        return views.back();
    };
    g.submit_now([&](VkCommandBuffer cmd) {
        transition(cmd, made, kGeneral, VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT,
                   VK_ACCESS_2_MEMORY_WRITE_BIT);
        if (any) {
            transition(cmd, heads, kGeneral, VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT,
                       VK_ACCESS_2_MEMORY_WRITE_BIT);
        }
    });
    constexpr std::uint32_t kGroups = VIPER_VEIL_SIZE / 8;
    for (std::uint32_t i = 0; i < VIPER_VEILS; ++i) {
        const clouds::Veil& v = all[i];
        numbers[i] = {v.height, v.thick, v.cover > 0.0F ? v.deep : 0.0F, 0.0F};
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
        const VkDescriptorSet form = set({{7, view(heads, 0)}});
        const VkDescriptorSet trail = set({{0, heads.view}, {7, view(made, i)}});
        g.submit_now([&](VkCommandBuffer cmd) {
            run(cmd, "clouds_veil.comp+HEADS", form, push, {kGroups, kGroups, 1});
            fill_mips(cmd, heads);
        });
        g.submit_now([&](VkCommandBuffer cmd) {
            run(cmd, "clouds_veil.comp", trail, push, {kGroups, kGroups, 1});
        });
    }
    g.submit_now([&](VkCommandBuffer cmd) {
        if (any) {
            fill_mips(cmd, made);
        }
        transition(cmd, made, kRead,
                   VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT | VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
                   VK_ACCESS_2_SHADER_SAMPLED_READ_BIT);
    });
    for (VkImageView& v : views) {
        g.destroy_later(v);
    }
    g.destroy(heads);
    return made;
}

void CloudsKit::run(VkCommandBuffer cmd, const std::string& shader, VkDescriptorSet set,
                    const void* push, std::uint32_t bytes, std::array<std::uint32_t, 3> size) {
    auto it = pipes_.find(shader);
    if (it == pipes_.end()) {
        it = pipes_.emplace(shader, create_compute_pipeline(gpu_, shader, layout_)).first;
        ok_ = ok_ && it->second != VK_NULL_HANDLE;
    }
    if (!ok_) {
        return;
    }
    vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, it->second);
    vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, layout_, 0, 1, &set, 0, nullptr);
    vkCmdPushConstants(cmd, layout_, VK_SHADER_STAGE_ALL, 0, bytes, push);
    vkCmdDispatch(cmd, size[0], size[1], size[2]);
    in_turn(cmd);
}

}  // namespace viper::render
