// What makes the clouds' volumes and maps: compute shaders that all take the same kind of set,
// textures, storage images and buffers by their binding.
#pragma once

#include "context.hpp"

#include <viper/render/clouds_weather.hpp>

#include <array>
#include <cstdint>
#include <initializer_list>
#include <map>
#include <shared.h>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace viper::render {

class CloudsKit {
public:
    static constexpr VkImageLayout kGeneral = VK_IMAGE_LAYOUT_GENERAL;
    static constexpr VkImageLayout kRead = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
    static constexpr std::uint32_t kStorage = 6;  // the bindings from here on are storage images
    static constexpr std::uint32_t kBuffers = 10;
    static constexpr std::uint32_t kBindings = 13;

    struct Bound {
        std::uint32_t binding;
        VkImageView view;
        VkImageLayout layout = kGeneral;
    };
    using Images = std::initializer_list<Bound>;
    using Buffers = std::initializer_list<std::pair<std::uint32_t, const Buffer*>>;

    CloudsKit(Gpu& gpu, VkSampler sampler, std::uint32_t sets);
    ~CloudsKit();
    CloudsKit(const CloudsKit&) = delete;
    CloudsKit& operator=(const CloudsKit&) = delete;
    CloudsKit(CloudsKit&&) = delete;
    CloudsKit& operator=(CloudsKit&&) = delete;

    // False once anything could not be made.
    [[nodiscard]] bool ok() const noexcept { return ok_; }

    [[nodiscard]] VkDescriptorSet set(Images images, Buffers buffers = {});
    void write(VkDescriptorSet set, Images images, Buffers buffers = {});

    [[nodiscard]] static ImageDesc volume(VkFormat format, int size, int layers,
                                          std::uint32_t mips = 1);
    [[nodiscard]] Image image(const ImageDesc& desc, std::string_view name);
    // Of a volume in the layout GENERAL, whose first mip a shader has just written, the others.
    static void fill_mips(VkCommandBuffer cmd, const Image& image);
    // What clouds are like from place to place, for clouds_low_shapes.glsl.
    [[nodiscard]] Image map(const std::vector<clouds::Place>& places);
    // The same in steps: as the image takes it, and from there into it (in the layout for that).
    static constexpr std::uint32_t kMapLayers = 3;
    static constexpr VkDeviceSize kMapBytes =
        sizeof(clouds::Place) * clouds::kPlaces * clouds::kPlaces;
    static void map_texels(const std::vector<clouds::Place>& places, void* to);
    static void copy_map(VkCommandBuffer cmd, const Buffer& from, const Image& to);
    // The tile of eddies that are too small for the field (clouds_weather_noise.comp).
    [[nodiscard]] Image small_eddies(bool shapes);
    // Air with eddies of one size laid over what all larger ones have made of it
    // (clouds_weather_eddies.comp).
    struct Stirred {
        Image water;
        Image force;  // how strong each of them is
        Buffer air;   // clouds::eddy_air
        Buffer mean;  // of the force, at each height
        std::array<std::uint32_t, 3> groups{};
    };
    // `size`: the how manieth of clouds::eddy_sizes, `before` the water of the one before. `push`
    // says what the weather is like, and in the end what the next size has to know of this one.
    [[nodiscard]] Stirred stir(const clouds::Weather& weather, const clouds::Eddies& eddies,
                               int size, const Image& before, gpu::WeatherPush& push);
    // In pieces: one long piece of work would hold up all else that is drawn.
    void run_in_pieces(const std::string& shader, VkDescriptorSet set, gpu::WeatherPush& push,
                       const std::array<std::uint32_t, 3>& groups);
    void destroy(Stirred& stirred);
    // The maps of the veils of ice, and `numbers`: CloudsField::veil_numbers.
    [[nodiscard]] Image veils(const clouds::Weather& weather,
                              std::array<std::array<float, 4>, VIPER_VEILS>& numbers);

    // Workgroups for so many cells.
    [[nodiscard]] static std::uint32_t groups(std::uint32_t cells, std::uint32_t each = 8) {
        return (cells + each - 1) / each;
    }
    // What this shader writes the next one may read.
    template <typename Push>
    void run(VkCommandBuffer cmd, const std::string& shader, VkDescriptorSet set, const Push& push,
             std::array<std::uint32_t, 3> size) {
        static_assert(sizeof(Push) <= sizeof(gpu::WeatherPush));
        run(cmd, shader, set, &push, sizeof(Push), size);
    }

private:
    void run(VkCommandBuffer cmd, const std::string& shader, VkDescriptorSet set, const void* push,
             std::uint32_t bytes, std::array<std::uint32_t, 3> size);

    Gpu& gpu_;
    VkSampler sampler_;
    bool ok_ = false;
    VkDescriptorSetLayout set_layout_ = VK_NULL_HANDLE;
    VkPipelineLayout layout_ = VK_NULL_HANDLE;
    VkDescriptorPool pool_ = VK_NULL_HANDLE;
    std::map<std::string, VkPipeline> pipes_;
};

}  // namespace viper::render
