#include <viper/core/dmath.hpp>
#include <viper/render/stress_shadow.hpp>

#include <algorithm>
#include <cmath>
#include <numbers>

namespace viper::render::stress {

namespace {

constexpr auto kShare = static_cast<float>(kSunUsableShare);
constexpr float kMinStride = 0.75F;  // between four fetches, texels

float3 to_f3(const sim::Vec3& v) {
    return to_float(v);
}

float4 f4(const float3& v, float w) {
    return {v.x, v.y, v.z, w};
}

float3 xyz(const float4& v) {
    return {v.x, v.y, v.z};
}

// How much of its last `share` a fraction 0..1 is into.
float ramp(float x, float share) {
    return std::clamp((x - (1.0F - share)) / share, 0.0F, 1.0F);
}

float2 position_in(const SunReceiver& r, int level, const float3& rel) {
    const float4& l = r.level[static_cast<std::size_t>(level)];
    return {dot(xyz(r.row_x), rel) + l.x, dot(xyz(r.row_y), rel) + l.y};
}

}  // namespace

SunMaps make_sun_maps(const SunMapsInput& in) noexcept {
    SunMaps m;
    m.elevation_deg = core::dm::asin(std::clamp(in.sun.z, -1.0, 1.0)) * (180.0 / std::numbers::pi);
    m.fade = static_cast<float>(
        std::clamp((m.elevation_deg - kSunFadeOutDeg) / (kSunFullDeg - kSunFadeOutDeg), 0.0, 1.0));
    m.count = std::clamp(in.levels, 1, kSunLevels);
    m.z_min = in.z_min;
    m.z_max = std::max(in.z_max, in.z_min + 1.0);
    if (!(m.fade > 0.0F)) {
        return m;
    }
    m.c_x = in.sun.x / in.sun.z;
    m.c_y = in.sun.y / in.sun.z;
    const double ground = in.eye.z - in.height_agl;
    const double u_x = in.eye.x - ground * m.c_x;
    const double u_y = in.eye.y - ground * m.c_y;
    double width = kSunFinestWidth;
    for (int i = 0; i < m.count; ++i, width *= 2.0) {
        SunLevel& l = m.levels[static_cast<std::size_t>(i)];
        l.width = width;
        l.texel = width / static_cast<double>(in.size);
        l.centre_x = std::floor(u_x / l.texel + 0.5) * l.texel;
        l.centre_y = std::floor(u_y / l.texel + 0.5) * l.texel;
        if (width * kSunUsableShare < in.height_agl) {
            m.first = i + 1;
        }
    }
    return m;
}

float3 sun_clip(const SunMaps& maps, int level, const float3& p) noexcept {
    const SunLevel& l = maps.levels[static_cast<std::size_t>(level)];
    const float k = static_cast<float>(2.0 / l.width);
    const float x = p.x - static_cast<float>(l.centre_x) - p.z * static_cast<float>(maps.c_x);
    const float y = p.y - static_cast<float>(l.centre_y) - p.z * static_cast<float>(maps.c_y);
    const float depth = (p.z - static_cast<float>(maps.z_min)) *
                        static_cast<float>(1.0 / (maps.z_max - maps.z_min));
    return {x * k, y * k, depth};
}

CasterParams make_caster_params(const SunMaps& maps, int level, bool trees) noexcept {
    const SunLevel& l = maps.levels[static_cast<std::size_t>(level)];
    CasterParams p;
    p.planes.eyes = 1;
    p.trees = trees && level < kSunTreeLevels;
    // A building of this height throws a shadow one texel long.
    p.min_height = static_cast<float>(l.texel / std::hypot(maps.c_x, maps.c_y));
    const double half = 0.5 * l.width;
    // The box's four sides are planes that lean along the sun.
    const auto side = [](double nx, double ny, double nz, double w) {
        const double len = std::sqrt(nx * nx + ny * ny + nz * nz);
        return float4{static_cast<float>(nx / len), static_cast<float>(ny / len),
                      static_cast<float>(nz / len), static_cast<float>(w / len)};
    };
    p.planes.planes[0] = side(1.0, 0.0, -maps.c_x, half - l.centre_x);
    p.planes.planes[1] = side(-1.0, 0.0, maps.c_x, half + l.centre_x);
    p.planes.planes[2] = side(0.0, 1.0, -maps.c_y, half - l.centre_y);
    p.planes.planes[3] = side(0.0, -1.0, maps.c_y, half + l.centre_y);
    p.planes.planes[4] = {0.0F, 0.0F, 0.0F, 1.0F};
    p.planes.planes[5] = {0.0F, 0.0F, 0.0F, 1.0F};
    return p;
}

bool casts(const CasterParams& params, MeshMode mode, const Sphere& s, float height) noexcept {
    const bool wanted = mode == MeshMode::Instanced ? params.trees : height >= params.min_height;
    return wanted && in_frusta(params.planes, s);
}

SunReceiver make_sun_receiver(const SunMaps& maps, const SceneFrame& frame,
                              const sim::Vec3& ref_eye, float strength) noexcept {
    SunReceiver r;
    const sim::Vec3 east = frame.to_ecef * sim::Vec3{1.0, 0.0, 0.0};
    const sim::Vec3 north = frame.to_ecef * sim::Vec3{0.0, 1.0, 0.0};
    const sim::Vec3 up = frame.to_ecef * sim::Vec3{0.0, 0.0, 1.0};
    const sim::Vec3 eye = frame.to_ecef.transposed() * (ref_eye - frame.origin_ecef);
    const double range = maps.z_max - maps.z_min;
    r.row_x = f4(to_f3(east - up * maps.c_x), 0.0F);
    r.row_y = f4(to_f3(north - up * maps.c_y), 0.0F);
    r.row_z = f4(to_f3(up * (1.0 / range)), static_cast<float>((eye.z - maps.z_min) / range));
    r.east = f4(to_f3(east), static_cast<float>(static_cast<double>(kSunDepthBiasM) / range));
    r.north = f4(to_f3(north), 0.0F);
    r.info = {static_cast<float>(maps.first), static_cast<float>(maps.count), maps.fade, strength};
    const double u_x = eye.x - eye.z * maps.c_x;
    const double u_y = eye.y - eye.z * maps.c_y;
    for (int i = 0; i < maps.count; ++i) {
        const SunLevel& l = maps.levels[static_cast<std::size_t>(i)];
        r.level[static_cast<std::size_t>(i)] = {
            static_cast<float>(u_x - l.centre_x), static_cast<float>(u_y - l.centre_y),
            static_cast<float>(l.texel), static_cast<float>(l.width)};
    }
    return r;
}

std::string_view sun_filter_name(SunFilter f) noexcept {
    switch (f) {
        case SunFilter::Full: return "full";
        case SunFilter::Narrow: return "narrow";
        case SunFilter::Two: return "two";
        case SunFilter::Mixed: return "mixed";
    }
    return "full";
}

std::optional<SunFilter> parse_sun_filter(std::string_view name) noexcept {
    for (const SunFilter f : kSunFilters) {
        if (name == sun_filter_name(f)) {
            return f;
        }
    }
    return std::nullopt;
}

int sun_fetches(SunFilter f, float spread, float texel) noexcept {
    // Up to kMinStride the fetches only soften the edge; beyond, they average the pixel.
    const bool two = f == SunFilter::Two || (f == SunFilter::Mixed && spread <= kMinStride * texel);
    return two ? 2 : 4;
}

float sun_blend_share(SunFilter f) noexcept {
    return f == SunFilter::Narrow || f == SunFilter::Mixed ? kSunNarrowShare : kSunBlendShare;
}

SunLookup sun_lookup(const SunReceiver& r, const float3& rel, const float3& drx, const float3& dry,
                     SunFilter filter) noexcept {
    SunLookup out;
    const float share = sun_blend_share(filter);
    const int first = static_cast<int>(r.info.x);
    const int count = static_cast<int>(r.info.y);
    float by_position = 0.0F;
    for (int i = first; i < count && !out.inside; ++i) {
        const float2 p = position_in(r, i, rel);
        const float reach = std::max(std::abs(p.x), std::abs(p.y)) /
                            (r.level[static_cast<std::size_t>(i)].w * kShare);
        if (reach < 1.0F) {
            out.inside = true;
            const bool last = i == count - 1;
            out.fade_out = last ? ramp(reach, kSunBlendShare) : 0.0F;
            by_position = static_cast<float>(i) + (last ? 0.0F : ramp(reach, share));
        }
    }
    if (!out.inside) {
        return out;
    }
    // The pixel's footprint in the map: an ellipse with these two axes.
    const float2 du{dot(xyz(r.row_x), drx), dot(xyz(r.row_y), drx)};
    const float2 dv{dot(xyz(r.row_x), dry), dot(xyz(r.row_y), dry)};
    const float m11 = du.x * du.x + dv.x * dv.x;
    const float m22 = du.y * du.y + dv.y * dv.y;
    const float m12 = du.x * du.y + dv.x * dv.y;
    const float a = m11 + m22;
    const float det = du.x * dv.y - du.y * dv.x;
    const float long2 = 0.5F * (a + std::sqrt(std::max(a * a - 4.0F * det * det, 0.0F)));
    const float long_axis = std::sqrt(long2);
    const float short_axis = std::abs(det) / std::max(long_axis, 1e-6F);
    float2 axis{long2 - m22, m12};
    const float2 other{m12, long2 - m11};
    if (other.x * other.x + other.y * other.y > axis.x * axis.x + axis.y * axis.y) {
        axis = other;
    }
    const float n = std::sqrt(axis.x * axis.x + axis.y * axis.y);
    if (n > 0.0F) {
        out.axis = {axis.x / n, axis.y / n};
    }
    out.spread = 0.25F * long_axis;
    const float wanted = std::max({short_axis, out.spread, 1e-6F});
    const float by_size = std::log2(wanted / r.level[0].z);
    const float whole = std::floor(by_size);
    const float level = std::min(std::max(by_position, whole + ramp(by_size - whole, share)),
                                 static_cast<float>(count - 1));
    out.level = static_cast<int>(level);
    out.blend = level - std::floor(level);
    return out;
}

float sun_visibility(const SunReceiver& r, const float3& rel, const float3& drx, const float3& dry,
                     const float3& normal, const float3& sun, const SunFetch& fetch,
                     SunFilter filter) {
    if (dot(normal, sun) <= 0.0F) {
        return 1.0F;
    }
    const SunLookup l = sun_lookup(r, rel, drx, dry, filter);
    if (!l.inside) {
        return 1.0F;
    }
    // Ground below every caster is below depth 0, which only D16 clamps by itself.
    const float depth = std::max(dot(xyz(r.row_z), rel) + r.row_z.w + r.east.w, 0.0F);
    const float2 shift{dot(xyz(r.east), normal), dot(xyz(r.north), normal)};
    const auto level_visibility = [&](int i) {
        const float4& box = r.level[static_cast<std::size_t>(i)];
        const float texel = box.z;
        const float2 p = position_in(r, i, rel);
        const int fetches = sun_fetches(filter, l.spread, texel);
        const auto count = static_cast<float>(fetches);
        // Fewer fetches lie further apart: the length they cover stays the same.
        const float step = std::max(l.spread, kMinStride * texel) * (4.0F / count);
        float sum = 0.0F;
        for (int k = 0; k < fetches; ++k) {
            const float along = (static_cast<float>(k) - 0.5F * (count - 1.0F)) * step;
            const float across = (k % 2 == 0 ? 0.25F : -0.25F) * texel;
            const float x =
                p.x + shift.x * kSunNormalTexels * texel + l.axis.x * along - l.axis.y * across;
            const float y =
                p.y + shift.y * kSunNormalTexels * texel + l.axis.y * along + l.axis.x * across;
            sum += fetch(i, {x / box.w + 0.5F, y / box.w + 0.5F}, depth);
        }
        return sum / count;
    };
    float v = level_visibility(l.level);
    if (l.blend > 0.0F) {
        v += (level_visibility(l.level + 1) - v) * l.blend;
    }
    v += (1.0F - v) * l.fade_out;
    return 1.0F + (v - 1.0F) * r.info.z;
}

}  // namespace viper::render::stress
