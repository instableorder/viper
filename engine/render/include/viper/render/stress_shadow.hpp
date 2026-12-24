// Sun shadows of the stress scene's solids: the maths of the maps and of the
// lookup, in C++ as the reference of shaders/stress_shadow.vert,
// shaders/stress_cull.comp (casters) and shaders/sun_visibility.glsl.
//
// A map is a depth image over the scene frame's ground plane (z = 0), looked
// along the sun: a point p lands at u = p.xy - p.z * c, with c = s.xy / s.z
// for the unit vector s to the sun, and stores its height, so the highest
// caster on a sun ray wins and a receiver is lit if nothing stored is above it.
// Flat ground and flat roofs have one depth over the map and cannot shadow
// themselves, and a texel is the same size on the ground at every sun height.
//
// Levels are boxes of 512 m, 1 km, 2 km, ... around the eye, each snapped to
// its own texels in the map plane, so a standing object keeps its texels as
// the eye moves. Level i is used up to 7/16 of its width from its centre.
#pragma once

#include <viper/render/math.hpp>
#include <viper/render/stress_content.hpp>
#include <viper/render/stress_cull.hpp>

#include <array>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <optional>
#include <string_view>

namespace viper::render::stress {

inline constexpr int kSunLevels = 6;
inline constexpr double kSunFinestWidth = 512.0;  // m, the box of level 0
inline constexpr double kSunUsableShare = 7.0 / 16.0;
inline constexpr int kSunTreeLevels = 4;  // trees cast into the levels below this
// The shadows fade out between these sun elevations; below, nothing is drawn.
inline constexpr double kSunFadeOutDeg = 3.0;
inline constexpr double kSunFullDeg = 5.0;
inline constexpr float kSunDepthBiasM = 0.1F;
inline constexpr float kSunNormalTexels = 1.5F;  // bias along the normal's horizontal part
inline constexpr float kSunBlendShare = 0.25F;   // of a level that mixes with the next
inline constexpr float kSunNarrowShare = 0.1F;   // the same for the lookups with narrow bands

// How a receiver reads the maps. Each is a build of the receiver shaders of its own.
enum class SunFilter : std::uint8_t {
    Full,    // four fetches a level, wide bands where two levels mix
    Narrow,  // narrow bands: fewer pixels read two levels
    Two,     // two fetches a level
    Mixed,   // narrow bands, and four fetches only where a pixel is long in the map
};
inline constexpr std::array kSunFilters{SunFilter::Full, SunFilter::Narrow, SunFilter::Two,
                                        SunFilter::Mixed};
[[nodiscard]] std::string_view sun_filter_name(SunFilter f) noexcept;
[[nodiscard]] std::optional<SunFilter> parse_sun_filter(std::string_view name) noexcept;
// Of a level with this texel, for a pixel with this SunLookup::spread.
[[nodiscard]] int sun_fetches(SunFilter f, float spread, float texel) noexcept;
[[nodiscard]] float sun_blend_share(SunFilter f) noexcept;

struct SunLevel {
    double centre_x = 0.0;  // map plane, a whole multiple of the texel
    double centre_y = 0.0;
    double width = 0.0;  // m
    double texel = 0.0;  // m
};

struct SunMaps {
    double c_x = 0.0;  // metres the map position shifts per metre of height
    double c_y = 0.0;
    double elevation_deg = 0.0;  // of the sun above the scene's ground plane
    double z_min = 0.0;          // heights (scene frame) that depth 0 and 1 stand for
    double z_max = 1.0;
    float fade = 0.0F;  // 0: the sun is too low, 1: full shadows
    int first = 0;      // levels [first, count) are on
    int count = 0;
    std::array<SunLevel, kSunLevels> levels{};

    [[nodiscard]] bool active() const noexcept { return fade > 0.0F && first < count; }
};

struct SunMapsInput {
    sim::Vec3 sun;            // unit, scene frame
    sim::Vec3 eye;            // the middle of the eyes, scene frame
    double height_agl = 0.0;  // of the eye above the ground, m
    double z_min = 0.0;       // of everything that casts
    double z_max = 1.0;
    std::uint32_t size = 2048;  // texels of a level's side
    int levels = kSunLevels;    // 1 to kSunLevels
};
[[nodiscard]] SunMaps make_sun_maps(const SunMapsInput& in) noexcept;

// Clip position (x and y -1..1 over the level's box, z the depth) of a scene
// frame point, as stress_shadow.vert computes it.
[[nodiscard]] float3 sun_clip(const SunMaps& maps, int level, const float3& p) noexcept;

// What the cull keeps for a level: the planes of its box along the sun, a
// smallest building height (one texel of shadow) and whether trees cast.
struct CasterParams {
    CullParams planes;
    float min_height = 0.0F;
    bool trees = false;
};
[[nodiscard]] CasterParams make_caster_params(const SunMaps& maps, int level, bool trees) noexcept;
[[nodiscard]] bool casts(const CasterParams& params, MeshMode mode, const Sphere& s,
                         float height) noexcept;

// What a receiver reads (gpu::SunShadow has the same layout). Positions are
// ECEF metres from the view's reference eye.
struct SunReceiver {
    float4 row_x;  // map x per metre of position
    float4 row_y;
    float4 row_z;  // depth per metre of position, w the reference eye's depth
    float4 east;   // the scene frame's east in ECEF, w the depth bias
    float4 north;  // the same for north
    float4 info;   // x first level, y level count, z fade, w strength on the ground
    std::array<float4, kSunLevels> level{};  // xy reference eye from the centre, z texel, w width
};
[[nodiscard]] SunReceiver make_sun_receiver(const SunMaps& maps, const SceneFrame& frame,
                                            const sim::Vec3& ref_eye, float strength) noexcept;

// The level choice and fetch pattern for a pixel whose position changes by
// drx and dry per screen pixel.
struct SunLookup {
    bool inside = false;  // false: out of every level's reach (lit)
    int level = 0;
    float blend = 0.0F;     // share of level + 1
    float fade_out = 0.0F;  // share of "lit" at the outer edge
    float spread = 0.0F;    // length of the pixel's long axis / 4, map metres
    float2 axis{1.0F, 0.0F};
};
[[nodiscard]] SunLookup sun_lookup(const SunReceiver& r, const float3& rel, const float3& drx,
                                   const float3& dry, SunFilter filter = SunFilter::Full) noexcept;

// One comparison fetch: 1 lit, 0 shadowed, at uv of a level's layer.
using SunFetch = std::function<float(int level, float2 uv, float reference_depth)>;
// sun_visibility(): 1 lit .. 0 shadowed. `normal` is the surface's, ECEF.
[[nodiscard]] float sun_visibility(const SunReceiver& r, const float3& rel, const float3& drx,
                                   const float3& dry, const float3& normal, const float3& sun,
                                   const SunFetch& fetch, SunFilter filter = SunFilter::Full);

}  // namespace viper::render::stress
