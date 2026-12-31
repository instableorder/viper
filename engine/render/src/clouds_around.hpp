// The clouds of a weather that is not the same everywhere (clouds::Place), around the aircraft: in
// boxes, one in the other, the wider the coarser (shaders/clouds_boxes.h). Low clouds are shapes
// that need nothing but the numbers of their place (shaders/clouds_low_shapes.glsl), so any part of
// a box can be made at any time.
//
// As the aircraft goes on the boxes go with it, a tile at a time. What a box leaves behind on one
// side is overwritten with what comes on the other: a strip of it, one tile wide, in many small
// pieces of work over some seconds. It is ready before it is seen: a box is only used up to
// VIPER_BOX_USED. When the weather goes on, strips where it has changed are made anew in the same
// way, in their place.
//
//   field, clear, sun, open   of all boxes, one over the other
//   ground                    the depth of cloud over the ground (the caller's), a map for each box
//
// The march reads them (shaders/clouds_weather.glsl).
#pragma once

#include "clouds_kit.hpp"
#include "context.hpp"
#include "feature.hpp"

#include <viper/render/clouds_weather.hpp>
#include <viper/render/math.hpp>
#include <viper/sim/vec.hpp>

#include <array>
#include <cstdint>
#include <memory>
#include <optional>
#include <shared.h>
#include <vector>

namespace viper::render {

class CloudsAround {
public:
    struct Now {
        sim::Vec3 sun;     // towards it (ECEF)
        float3 field_sun;  // clouds::field_sun
        float2 eye;        // its place in the field (m)
    };
    struct Changed {
        bool ground = false;  // the depth of cloud over the ground
        bool all = false;     // so much that no picture of them from before is of use
    };

    // `places`: over VIPER_AROUND_M. `across`: linear, repeats over the ground only.
    CloudsAround(RenderContext& ctx, const clouds::Weather& weather,
                 const std::vector<clouds::Place>& places, VkSampler across);
    ~CloudsAround();
    CloudsAround(const CloudsAround&) = delete;
    CloudsAround& operator=(const CloudsAround&) = delete;
    CloudsAround(CloudsAround&&) = delete;
    CloudsAround& operator=(CloudsAround&&) = delete;

    // False (logged) if they could not be made.
    [[nodiscard]] bool ok() const noexcept { return ok_; }

    // Renews what has to follow the sun and the aircraft, a part of it in each frame. `ground`: the
    // maps of the depth of cloud over the ground, VIPER_BOX_GROUND_SIZE wide, one for each box.
    Changed prepare(PrepareContext& ctx, const Now& now, Image& ground);
    // The weather has gone on: the same map with other numbers.
    void set_places(const std::vector<clouds::Place>& places);
    // Nothing is left to be renewed as long as nothing moves.
    [[nodiscard]] bool settled() const noexcept {
        return lit_ && next_part_ == 0 && strips_.empty();
    }
    // Between which heights over the base there is any cloud (m).
    [[nodiscard]] float low() const noexcept { return low_; }
    [[nodiscard]] float high() const noexcept { return high_; }

    Image field;  // shapes: how far it is to the cloud's rim, and how torn that is
    Image noise;  // what is too small for them, added near the eye
    Image clear;  // how far it is to the next cloud
    Image open;   // what light goes every way there
    Image sun;    // how much cloud there is towards the sun
    Image veils;  // maps of the veils of ice high above (shaders/clouds_veils.glsl), a layer for
                  // each kind
    // clouds_veils.glsl: the height, thickness and depth of each.
    std::array<std::array<float, 4>, VIPER_VEILS> veil_numbers{};

private:
    // A piece of work: cells of a box, `from` and `size` along the ground, some layers of it.
    struct Part {
        int box = 0;
        std::array<int, 2> from{};
        std::array<int, 2> size{};
        int first = 0;
        int layers = 0;
    };
    // The layers of light that are worked on at once.
    static constexpr int kSlab = 8;
    static constexpr int kSlabs = VIPER_BOX_LIGHT_LAYERS / kSlab;
    // The rows of a slab that are brought up to where the sun is in one frame, and how many slabs.
    static constexpr int kRows = 16;
    static constexpr int kThrownParts = kSlabs * VIPER_BOX_LIGHT_SIZE / kRows;

    static constexpr int kTiles = 16;
    static constexpr int kTile = VIPER_BOX_SIZE / kTiles;  // voxels of the field
    // clouds_boxes_store.comp says for so many voxels at once whether there is cloud.
    static_assert(VIPER_BOX_SIZE == 4 * VIPER_BOX_CLEAR_SIZE);
    static constexpr int kLayers = 8;  // of the field in one piece
    enum class Step : std::uint8_t { Field, Clear, Ground, Sun, Thrown };
    struct Piece {
        Step step = Step::Field;
        int axis = 0;  // pc.axis in clouds_boxes_clear.comp and clouds_weather_thrown.comp
        Part part;
    };

    // One of the kTiles strips of a box across an axis (0: at the same x), to be made again.
    struct Strip {
        int box = 0;
        int axis = 0;
        int tile = 0;               // in the volume
        bool in_place = false;      // the weather there has changed, not the place
        std::vector<Piece> pieces;  // all that has to be done for it, in this order,
        std::size_t done = 0;       // and so many of them are
    };

    [[nodiscard]] static Part slab(int i);
    // Between which layers there may be any cloud in a tile of the volume, as the weather is now.
    [[nodiscard]] std::array<int, 2> cloudy_layers(int box, std::array<int, 2> tile) const;
    // Air that eddies have stirred, for flat banks (shaders/clouds_boxes_stirred.comp); and how dry
    // it has to be for a share of the sky to be cloud.
    [[nodiscard]] Image stirred_air(VkSampler across);
    // The map as the shaders read it: that dryness as Place::banks.
    [[nodiscard]] std::vector<clouds::Place> as_stored(std::vector<clouds::Place> places) const;
    // Between which heights over the base there may be any cloud between these places of the map
    // (m).
    [[nodiscard]] std::optional<std::array<float, 2>> cloudy_between(std::array<int, 2> from,
                                                                     std::array<int, 2> to) const;
    // The same for all of it, as far as the boxes reach.
    [[nodiscard]] std::array<float, 2> all_cloudy() const;
    [[nodiscard]] std::vector<Piece> pieces_of(const Strip& strip);
    [[nodiscard]] gpu::WeatherPush push_for(const Part& part) const;
    void run(VkCommandBuffer cmd, const Piece& piece);
    // `pieces`: all of the same step.
    void add_pass(PrepareContext& ctx, Image& ground, std::vector<Piece> pieces);
    // Makes all boxes, at once.
    [[nodiscard]] bool make_all(std::uint32_t slot);
    // Moves the boxes to where the eye is, and says which strips are to be made for that. False: it
    // has jumped.
    [[nodiscard]] bool follow(float2 eye);
    // The next pieces of work on the strips. True if the depth over the ground has changed.
    [[nodiscard]] bool work(PrepareContext& ctx, Image& ground);

    RenderContext& ctx_;
    clouds::Weather weather_;
    bool ok_ = false;
    float low_ = 0.0F;
    float high_ = 0.0F;
    std::vector<clouds::Place> map_;
    std::unique_ptr<CloudsKit> kit_;
    Image stirred_;
    bool stirred_ok_ = false;
    std::array<float, 33> dry_{};  // g/kg, for shares of the sky from 0 to 1
    Image places_;
    Image wet_;
    Image occupied_;
    std::array<Image, 2> ways_;
    std::array<std::array<int, 2>, VIPER_BOXES>
        middle_{};  // of each box in the field, in its tiles
    // cloudy_layers() of what each tile holds.
    std::array<std::array<std::array<int, 2>, static_cast<std::size_t>(kTiles) * kTiles>,
               VIPER_BOXES>
        had_{};
    bool made_ = false;
    std::vector<Strip> strips_;
    // The map on its way to the GPU, one buffer for each frame in flight; and how much it has
    // changed over each strip (axis 0) since that was made, over what one sees.
    std::array<Buffer, kFramesInFlight> staging_{};
    bool new_map_ = false;
    std::array<std::array<float, kTiles>, VIPER_BOXES> stale_{};
    float3 to_sun_;
    sim::Vec3 lit_by_;
    bool lit_ = false;
    int next_part_ = 0;
    std::vector<Piece> throws_;  // what is left to be done after the sun has jumped
    VkDescriptorSet store_set_ = VK_NULL_HANDLE;
    std::array<VkDescriptorSet, 3> clear_sets_{};  // one for each axis
    VkDescriptorSet sun_set_ = VK_NULL_HANDLE;
    VkDescriptorSet ground_set_ = VK_NULL_HANDLE;
    VkDescriptorSet thrown_set_ = VK_NULL_HANDLE;
    VkImage ground_ = VK_NULL_HANDLE;  // what ground_set_ writes
};

}  // namespace viper::render
