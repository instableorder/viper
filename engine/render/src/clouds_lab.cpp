#include "clouds_lab.hpp"

#include "shader_types.hpp"

#include <viper/core/log.hpp>

#include <algorithm>
#include <array>
#include <atomic>
#include <bit>
#include <cmath>
#include <fstream>
#include <iterator>
#include <random>
#include <thread>

namespace viper::render {

namespace {

// As in clouds_lab.glsl.
constexpr float kTile = 102.4F;
constexpr float kLow = -0.5F;
constexpr int kField = 1024;
constexpr int kLayers = 64;
constexpr float kCell = kTile / static_cast<float>(kField);
constexpr int kLight = 512;
constexpr int kLightLayers = 32;
constexpr int kClear = 256;
constexpr int kClearLayers = 16;
constexpr int kNoise = 96;

template <typename F>
void parallel(int n, const F& f) {
    std::atomic<int> next{0};
    std::vector<std::thread> pool;
    const unsigned threads = std::clamp(std::thread::hardware_concurrency(), 1U, 16U);
    for (unsigned t = 0; t < threads; ++t) {
        pool.emplace_back([&] {
            for (int i = next++; i < n; i = next++) {
                f(i);
            }
        });
    }
    for (std::thread& t : pool) {
        t.join();
    }
}

int wrap(int v, int n) {
    return ((v % n) + n) % n;
}

// x east, y up, z north, in Cloud Lab's units.
struct Lobe {
    float x, y, z, rx, ry, rz, k;
};

// Where the clouds are: wide flat patches with cumulus growing out of them, single cumulus of every
// size between them, and shreds.
class Layout {
public:
    std::vector<Lobe> lobes;

    Layout() {
        for (int i = 0; i < 30; ++i) {
            patch(at(), at(), 3.0F + 6.0F * std::pow(rnd(), 1.5F));
        }
        for (int i = 0; i < 90; ++i) {
            cumulus(at(), at(), 0.34F + 0.6F * std::pow(rnd(), 2.2F), 0.45F + 0.5F * rnd());
        }
        for (int i = 0; i < 60; ++i) {
            shred(at(), at());
        }
    }

private:
    float rnd() { return std::uniform_real_distribution<float>{0.0F, 1.0F}(rng_); }
    float jitter(float a) { return (2.0F * rnd() - 1.0F) * a; }
    float at() { return kTile * rnd(); }

    // cumulus() of Cloud Lab's forms.mjs, `s` times as large, `tall` times as high, and turned.
    void cumulus(float cx, float cz, float s, float tall) {
        const float turn = 6.2831853F * rnd();
        const float ca = std::cos(turn);
        const float sa = std::sin(turn);
        const auto puff = [&](float x, float y, float z, float rx, float ry, float rz,
                              float k = 0.095F) {
            const float a = std::sqrt(ca * ca * rx * rx + sa * sa * rz * rz);
            const float b = std::sqrt(sa * sa * rx * rx + ca * ca * rz * rz);
            lobes.push_back({cx + s * (ca * x - sa * z), s * tall * y, cz + s * (sa * x + ca * z),
                             s * a, s * std::max(tall, 0.6F) * ry, s * b, k * s});
        };
        const auto head = [&](float x, float y, float z, float r, float h, float d, int n) {
            puff(x, y, z, r, h, d);
            for (int i = 0; i < n; ++i) {
                const float a = rnd() * 6.2831853F;
                const float v = rnd() * 1.44F - 0.52F;
                const float u = std::sqrt(1.0F - v * v);
                const float size = 0.19F + rnd() * 0.34F;
                const float spread = 1.0F - size * 0.67F + rnd() * 0.23F;
                const float b = r * size;
                puff(x + r * spread * u * std::cos(a), y + h * v * spread,
                     z + d * u * std::sin(a) * spread, b, b * (0.78F + rnd() * 0.51F),
                     b * (0.84F + rnd() * 0.3F), 0.063F);
            }
        };
        const float tilt = jitter(0.17F);
        const float crown = jitter(0.42F);
        // Low horizontal shelf, then a series of updrafts of unequal age.
        puff(0.0F, 0.48F, 0.05F, 2.9F, 0.63F, 1.63F);
        for (int i = 0; i < 23; ++i) {
            const float x = jitter(3.12F);
            const float r = 0.38F + rnd() * 0.65F;
            const float z = jitter(1.35F) * std::sqrt(1.0F - (x / 3.5F) * (x / 3.5F));
            puff(x, 0.32F + rnd() * 0.28F, z, r * 1.33F, 0.36F + r * 0.25F, r * 0.96F);
        }
        constexpr float kHeads[][7] = {{-2.47F, .84F, .07F, .83F, .68F, .83F, 13},
                                       {-1.84F, 1.27F, .35F, .85F, .84F, .89F, 12},
                                       {-1.25F, 1.18F, -.61F, .77F, .90F, .83F, 13},
                                       {-.72F, 1.87F, .11F, 1.16F, 1.46F, 1.15F, 19},
                                       {-.58F, 3.F, .22F, 1.02F, 1.12F, .97F, 18},
                                       {.47F, 1.85F, .43F, 1.27F, 1.54F, 1.34F, 18},
                                       {.75F, 2.78F, .53F, .86F, .91F, .98F, 15},
                                       {.17F, 1.21F, -1.03F, 1.03F, 1.14F, .89F, 17},
                                       {1.51F, 1.5F, -.44F, 1.06F, 1.11F, .96F, 17},
                                       {2.3F, 1.F, .3F, .88F, .89F, .72F, 14},
                                       {3.1F, .6F, .25F, .62F, .48F, .57F, 8}};
        for (const auto& [x, y, z, r, h, d, n] : kHeads) {
            const float size = 1.0F + jitter(0.135F);
            if (rnd() < 0.2F) {
                continue;  // no two alike
            }
            head(x + jitter(0.23F) + tilt * y,
                 y + jitter(0.15F) + crown * std::max(0.0F, y - 1.0F) * 0.5F, z + jitter(0.26F),
                 r * size, h * size, d * size, static_cast<int>(n));
        }
        for (int i = 0; i < 26; ++i) {
            const float a = rnd() * 6.2831853F;
            const float b = 0.16F + 0.43F * rnd();
            puff(3.57F * std::cos(a) + jitter(0.46F), rnd() * 0.76F,
                 1.92F * std::sin(a) + jitter(0.32F), b, 0.47F * b, b * 0.7F);
        }
    }

    // Shallow cells side by side (stratocumulus() there), and cumulus out of the middle of it.
    void patch(float cx, float cz, float radius) {
        const float turn = 6.2831853F * rnd();
        const float drawn = 1.0F + 0.8F * rnd();
        const auto place = [&](float u, float v) {
            const float a = u * radius * std::sqrt(drawn);
            const float b = v * radius / std::sqrt(drawn);
            return std::array{cx + a * std::cos(turn) - b * std::sin(turn),
                              cz + a * std::sin(turn) + b * std::cos(turn)};
        };
        const int cells = static_cast<int>(2.3F * radius * radius);
        for (int i = 0; i < cells; ++i) {
            const float rho = std::sqrt(rnd());
            const float a = rnd() * 6.2831853F;
            const auto [x, z] = place(rho * std::cos(a), rho * std::sin(a));
            const float r = (0.55F + 0.8F * rnd()) * (1.15F - 0.5F * rho);
            lobes.push_back({x, 0.45F + jitter(0.13F), z, 1.3F * r, 0.55F * r, 0.95F * r, 0.14F});
            lobes.push_back({x - 0.6F * r, 0.6F + jitter(0.24F), z + jitter(0.5F), 0.8F * r,
                             0.5F * r, 0.7F * r, 0.095F});
        }
        const int growing = 1 + static_cast<int>(radius * rnd() * 0.9F);
        for (int i = 0; i < growing; ++i) {
            const float rho = 0.7F * std::sqrt(rnd());
            const float a = rnd() * 6.2831853F;
            const auto [x, z] = place(rho * std::cos(a), rho * std::sin(a));
            cumulus(x, z, (0.3F + 0.75F * rnd() * rnd()) * std::min(1.0F, radius / 5.0F),
                    0.6F + 0.5F * rnd());
        }
    }

    void shred(float cx, float cz) {
        const int parts = 3 + static_cast<int>(4.0F * rnd());
        for (int i = 0; i < parts; ++i) {
            const float r = 0.2F + 0.3F * rnd();
            lobes.push_back({cx + jitter(0.9F), 0.4F + 0.5F * rnd(), cz + jitter(0.5F), 1.4F * r,
                             0.7F * r, r, 0.06F});
        }
    }

    std::mt19937 rng_{18};
};

// scaffold() of forms.mjs over a volume that repeats: the smooth union of all lobes.
std::vector<std::uint8_t> scaffold(const std::vector<Lobe>& lobes) {
    std::vector<std::uint8_t> data(std::size_t{kField} * kField * kLayers, 0);
    constexpr int kBands = 64;
    constexpr float kGain = 127.5F / 0.84F;
    parallel(kBands, [&](int band) {
        const int row0 = band * kField / kBands;
        const int row1 = (band + 1) * kField / kBands;
        for (const Lobe& l : lobes) {
            const float r = std::min({l.rx, l.ry, l.rz});
            const float rel = 1.0F + std::min(0.86F, 0.49F / r);
            const auto range = [&](float middle, float reach) {
                return std::array{static_cast<int>(std::floor((middle - reach) / kCell)),
                                  static_cast<int>(std::ceil((middle + reach) / kCell))};
            };
            const auto [y0, y1] = range(l.z, l.rz * rel);
            const auto [x0, x1] = range(l.x, l.rx * rel);
            const auto [z0, z1] = range(l.y - kLow, l.ry * rel);
            const float width = l.k * kGain;
            for (int j = y0; j <= y1; ++j) {
                const int y = wrap(j, kField);
                if (y < row0 || y >= row1) {
                    continue;
                }
                const float dy = ((static_cast<float>(j) + 0.5F) * kCell - l.z) / l.rz;
                for (int k = std::max(z0, 0); k <= std::min(z1, kLayers - 1); ++k) {
                    const float dz = ((static_cast<float>(k) + 0.5F) * kCell + kLow - l.y) / l.ry;
                    const float part = dy * dy + dz * dz;
                    if (part > rel * rel) {
                        continue;
                    }
                    std::uint8_t* line =
                        &data[(static_cast<std::size_t>(k) * kField + static_cast<std::size_t>(y)) *
                              kField];
                    for (int i = x0; i <= x1; ++i) {
                        const float dx = ((static_cast<float>(i) + 0.5F) * kCell - l.x) / l.rx;
                        const float dist = part + dx * dx;
                        if (dist > rel * rel) {
                            continue;
                        }
                        const float v = 127.5F + kGain * r * (1.0F - std::sqrt(dist));
                        std::uint8_t& to = line[wrap(i, kField)];
                        const auto b = static_cast<float>(to);
                        const float t = std::max(0.0F, width - std::abs(b - v));
                        to = static_cast<std::uint8_t>(std::clamp(
                            std::max(v, b) + 0.25F * t * t / width + 0.5F, 0.0F, 255.0F));
                    }
                }
            }
        }
    });
    return data;
}

// In cells times ten: how far every cell is from the nearest that holds cloud, both as boxes.
std::vector<std::uint8_t> clear_of(std::span<const std::uint32_t> occupied) {
    constexpr int kReach = 25;
    constexpr float kFar = 1.0e6F;
    std::vector<float> d(occupied.size());
    std::transform(occupied.begin(), occupied.end(), d.begin(),
                   [](std::uint32_t o) { return o != 0 ? 0.0F : kFar; });
    for (int axis = 0; axis < 3; ++axis) {
        const std::vector<float> from = d;
        parallel(kClearLayers, [&](int z) {
            for (int y = 0; y < kClear; ++y) {
                for (int x = 0; x < kClear; ++x) {
                    float best = kFar;
                    for (int k = -kReach; k <= kReach; ++k) {
                        const int nz = axis == 2 ? z + k : z;
                        if (nz < 0 || nz >= kClearLayers) {
                            continue;
                        }
                        const int nx = axis == 0 ? wrap(x + k, kClear) : x;
                        const int ny = axis == 1 ? wrap(y + k, kClear) : y;
                        const auto gap = static_cast<float>(std::max(std::abs(k) - 1, 0));
                        best = std::min(
                            best, from[static_cast<std::size_t>((nz * kClear + ny) * kClear + nx)] +
                                      gap * gap);
                    }
                    d[static_cast<std::size_t>((z * kClear + y) * kClear + x)] = best;
                }
            }
        });
    }
    std::vector<std::uint8_t> out(d.size());
    std::transform(d.begin(), d.end(), out.begin(), [](float s) {
        // Less what the reads between texels and the noise reach over.
        const float cells = std::min(std::sqrt(s), static_cast<float>(kReach) - 1.0F) - 0.4F;
        return static_cast<std::uint8_t>(std::clamp(10.0F * cells, 0.0F, 255.0F));
    });
    return out;
}

// The noise with all its mips.
std::vector<std::uint8_t> load_cells(std::uint32_t& mips) {
    std::ifstream file{"data/clouds-lab/cells.dat", std::ios::binary};
    std::vector<std::uint8_t> all{std::istreambuf_iterator<char>{file}, {}};
    if (all.size() != std::size_t{kNoise} * kNoise * kNoise * 4) {
        return {};
    }
    mips = 1;
    std::size_t from = 0;
    for (std::size_t n = kNoise; n % 2 == 0 && n > 3; n /= 2) {
        const std::size_t to = all.size();
        const std::size_t half = n / 2;
        all.resize(to + half * half * half * 4);
        for (std::size_t i = 0; i < half * half * half * 4; ++i) {
            const std::size_t texel = i / 4;
            const std::size_t x = texel % half * 2;
            const std::size_t y = texel / half % half * 2;
            const std::size_t z = texel / half / half * 2;
            unsigned sum = 4;
            for (std::size_t c = 0; c < 8; ++c) {
                sum += all[from + (((z + c / 4) * n + y + c / 2 % 2) * n + x + c % 2) * 4 + i % 4];
            }
            all[to + i] = static_cast<std::uint8_t>(sum / 8);
        }
        from = to;
        ++mips;
    }
    return all;
}

ImageDesc volume(VkFormat format, std::uint32_t size, std::uint32_t layers, std::uint32_t mips,
                 VkImageUsageFlags usage) {
    ImageDesc d;
    d.format = format;
    d.extent = {size, size, layers};
    d.mips = mips;
    d.type = VK_IMAGE_TYPE_3D;
    d.view_type = VK_IMAGE_VIEW_TYPE_3D;
    d.usage = VK_IMAGE_USAGE_SAMPLED_BIT | usage;
    return d;
}

// Each mip out of the one before, all of them in the layout GENERAL, after a compute shader wrote
// the first and before others read it.
void fill_mips(VkCommandBuffer cmd, const Image& image) {
    constexpr VkImageLayout kGeneral = VK_IMAGE_LAYOUT_GENERAL;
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
                           VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT);
    }
}

}  // namespace

CloudsLab::CloudsLab(RenderContext& ctx, VkSampler sampler, VkSampler everywhere,
                     const Image& sun_depth)
    : ctx_(ctx), sampler_(sampler) {
    Gpu& g = ctx_.gpu();
    std::uint32_t mips = 1;
    const std::vector<std::uint8_t> noise = load_cells(mips);
    if (noise.empty()) {
        VIPER_LOG_ERROR("render", "clouds: data/clouds-lab/cells.dat is missing");
        return;
    }
    const Layout there;
    const std::vector<std::uint8_t> form = scaffold(there.lobes);
    constexpr VkImageUsageFlags kCopied = VK_IMAGE_USAGE_TRANSFER_DST_BIT;
    constexpr VkImageUsageFlags kMade = VK_IMAGE_USAGE_STORAGE_BIT |
                                        VK_IMAGE_USAGE_TRANSFER_SRC_BIT |
                                        VK_IMAGE_USAGE_TRANSFER_DST_BIT;
    field = g.create_image(volume(VK_FORMAT_R8G8_UNORM, kField, kLayers, 7, kMade), "lab field");
    lighting = g.create_image(volume(VK_FORMAT_R8G8B8A8_UNORM, kLight, kLightLayers, 6, kMade),
                              "lab light");
    occupied_ = g.create_buffer(std::size_t{kClear} * kClear * kClearLayers * 4,
                                VK_BUFFER_USAGE_STORAGE_BUFFER_BIT, true, "lab occupied");
    if (field.image == VK_NULL_HANDLE || lighting.image == VK_NULL_HANDLE ||
        occupied_.mapped == nullptr ||
        !upload_cloud_image(g, cells,
                            volume(VK_FORMAT_R8G8B8A8_UNORM, kNoise, kNoise, mips, kCopied), 4,
                            noise, "lab noise") ||
        !upload_cloud_image(g, form_, volume(VK_FORMAT_R8_UNORM, kField, kLayers, 1, kCopied), 1,
                            form, "lab form")) {
        return;
    }
    constexpr VkDescriptorType kTexture = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
    constexpr VkDescriptorType kStorage = VK_DESCRIPTOR_TYPE_STORAGE_IMAGE;
    constexpr VkShaderStageFlags kCompute = VK_SHADER_STAGE_COMPUTE_BIT;
    const BindingDesc bindings[] = {
        {0, kTexture, kCompute}, {1, kTexture, kCompute},
        {2, kStorage, kCompute}, {3, kTexture, kCompute},
        {4, kStorage, kCompute}, {5, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, kCompute},
        {6, kStorage, kCompute}};
    set_layout_ = create_set_layout(g, bindings);
    layout_ = ctx_.pipeline_layout(set_layout_);
    set_ = ctx_.allocate(set_layout_);
    field_top_ = g.create_view(field, VK_IMAGE_VIEW_TYPE_3D, 0, 1);
    lighting_top_ = g.create_view(lighting, VK_IMAGE_VIEW_TYPE_3D, 0, 1);
    field_pipe_ = create_compute_pipeline(g, "clouds_lab_field.comp", layout_);
    light_pipe_ = create_compute_pipeline(g, "clouds_lab_light.comp", layout_);
    sun_pipe_ = create_compute_pipeline(g, "clouds_lab_sun.comp", layout_);
    if (set_ == VK_NULL_HANDLE || field_pipe_ == VK_NULL_HANDLE || light_pipe_ == VK_NULL_HANDLE ||
        sun_pipe_ == VK_NULL_HANDLE) {
        return;
    }
    constexpr VkImageLayout kRead = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
    constexpr VkImageLayout kGeneral = VK_IMAGE_LAYOUT_GENERAL;
    DescriptorWriter()
        .image(0, kTexture, cells.view, kRead, everywhere)
        .image(1, kTexture, form_.view, kRead, sampler_)
        .image(2, kStorage, field_top_, kGeneral)
        .image(3, kTexture, field.view, kRead, sampler_)
        .image(4, kStorage, lighting_top_, kGeneral)
        .buffer(5, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, occupied_)
        .image(6, kStorage, sun_depth.view, kGeneral)
        .write(ctx_.device(), set_);
    auto* const cloudy = static_cast<std::uint32_t*>(occupied_.mapped);
    const std::span<std::uint32_t> all{cloudy, std::size_t{kClear} * kClear * kClearLayers};
    std::fill(all.begin(), all.end(), 0U);
    g.submit_now([&](VkCommandBuffer cmd) {
        for (Image* i : {&field, &lighting}) {
            transition(cmd, *i, kGeneral, VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
                       VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT);
        }
    });
    g.submit_now([&](VkCommandBuffer cmd) {
        vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, field_pipe_);
        vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, layout_, 1, 1, &set_, 0,
                                nullptr);
        vkCmdDispatch(cmd, kField / 8, kField / 8, kLayers / 8);
        fill_mips(cmd, field);
        memory_barrier(cmd, VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
                       VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT, VK_PIPELINE_STAGE_2_HOST_BIT,
                       VK_ACCESS_2_HOST_READ_BIT);
        transition(cmd, field, kRead,
                   VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT | VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
                   VK_ACCESS_2_SHADER_SAMPLED_READ_BIT);
    });
    const auto cloud =
        std::count_if(all.begin(), all.end(), [](std::uint32_t o) { return o != 0; });
    ok_ = upload_cloud_image(g, clear, volume(VK_FORMAT_R8_UNORM, kClear, kClearLayers, 1, kCopied),
                             1, clear_of(all), "lab clear");
    VIPER_LOG_INFO("render", "clouds: lab field of {} lobes, {:.1f} % of its cells hold cloud",
                   there.lobes.size(),
                   100.0 * static_cast<double>(cloud) / static_cast<double>(all.size()));
}

CloudsLab::~CloudsLab() {
    Gpu& g = ctx_.gpu();
    for (Image* i : {&cells, &field, &lighting, &clear, &form_}) {
        g.destroy_later(*i);
    }
    g.destroy_later(occupied_);
    g.destroy_later(field_top_);
    g.destroy_later(lighting_top_);
    g.destroy_later(field_pipe_);
    g.destroy_later(light_pipe_);
    g.destroy_later(sun_pipe_);
    if (layout_ != VK_NULL_HANDLE) {
        vkDestroyPipelineLayout(ctx_.device(), layout_, nullptr);
    }
    if (set_layout_ != VK_NULL_HANDLE) {
        vkDestroyDescriptorSetLayout(ctx_.device(), set_layout_, nullptr);
    }
}

void CloudsLab::add_light_pass(PrepareContext& ctx, Image& sun_depth,
                               const std::array<float, 4>& layer) {
    ctx.graph.add_pass(
        "clouds light",
        {{&field, Use::SampledCompute},
         {&lighting, Use::StorageWrite},
         {&sun_depth, Use::StorageWrite}},
        [this, layer, frame_set = ctx.frame_set](PassContext& c) {
            const VkDescriptorSet sets[] = {frame_set, set_};
            vkCmdBindPipeline(c.cmd, VK_PIPELINE_BIND_POINT_COMPUTE, light_pipe_);
            vkCmdBindDescriptorSets(c.cmd, VK_PIPELINE_BIND_POINT_COMPUTE, layout_, 0, 2, sets, 0,
                                    nullptr);
            vkCmdDispatch(c.cmd, kLight / 8, kLight / 8, kLightLayers / 4);
            vkCmdBindPipeline(c.cmd, VK_PIPELINE_BIND_POINT_COMPUTE, sun_pipe_);
            for (int l = 0; l < VIPER_CLOUDS_SUN_LAYERS; ++l) {
                gpu::CloudLightPush push{};
                push.layer = {layer[0], layer[1], layer[2], layer[3]};
                push.first = l;
                vkCmdPushConstants(c.cmd, layout_, VK_SHADER_STAGE_ALL, 0, sizeof(push), &push);
                vkCmdDispatch(c.cmd, VIPER_CLOUDS_SUN_SIZE / 8, VIPER_CLOUDS_SUN_SIZE / 8, 1);
            }
            fill_mips(c.cmd, lighting);
        });
}

}  // namespace viper::render
