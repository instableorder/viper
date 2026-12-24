#include <viper/render/stress_cull.hpp>

#include <algorithm>
#include <cmath>

namespace viper::render::stress {

namespace {

float4 plane(const float3& normal, const float3& eye) {
    return {normal.x, normal.y, normal.z, -dot(normal, eye)};
}

}  // namespace

CullParams make_cull_params(std::span<const CullView> eyes, const SceneFrame& frame,
                            std::array<float, 2> max_distance, float fade_fraction,
                            float min_pixels) {
    CullParams p;
    p.max_distance = max_distance;
    p.fade_fraction = fade_fraction;
    const Mat3d from_ecef = frame.to_ecef.transposed();
    const std::size_t n = std::min(eyes.size(), kMaxEyes);
    p.eyes = static_cast<std::uint32_t>(n);
    sim::Vec3 middle{};
    double pixels_per_tangent = 0.0;
    for (std::size_t i = 0; i < n; ++i) {
        const CullView& v = eyes[i];
        const sim::Vec3 e = from_ecef * (v.eye - frame.origin_ecef);
        middle = middle + e;
        pixels_per_tangent = std::max(pixels_per_tangent, v.pixels_per_tangent);
        const float3 eye = to_float(e);
        // A camera-space normal (x right, y down, z forward) into the scene frame.
        const auto in_scene = [&](double a, double b, double c) {
            const sim::Vec3 ecef =
                v.ecef_to_cam.r[0] * a + v.ecef_to_cam.r[1] * b + v.ecef_to_cam.r[2] * c;
            return to_float(sim::normalized(from_ecef * ecef));
        };
        float4* out = &p.planes[i * kPlanesPerEye];
        out[0] = plane(in_scene(1.0, 0.0, v.fov.left), eye);
        out[1] = plane(in_scene(-1.0, 0.0, v.fov.right), eye);
        out[2] = plane(in_scene(0.0, 1.0, v.fov.up), eye);
        out[3] = plane(in_scene(0.0, -1.0, v.fov.down), eye);
        out[4] = plane(in_scene(0.0, 0.0, 1.0), eye);
        out[5] = float4{0.0F, 0.0F, 0.0F, 1.0F};  // unused slot: always inside
    }
    if (n > 0) {
        p.eye = to_float(middle * (1.0 / static_cast<double>(n)));
    }
    if (min_pixels > 0.0F) {
        p.size_reach = static_cast<float>(pixels_per_tangent / static_cast<double>(min_pixels));
    }
    return p;
}

bool in_frusta(const CullParams& params, const Sphere& s) noexcept {
    for (std::uint32_t e = 0; e < params.eyes; ++e) {
        bool inside = true;
        for (std::size_t k = 0; k < kPlanesPerEye && inside; ++k) {
            const float4& pl = params.planes[e * kPlanesPerEye + k];
            inside = pl.x * s.centre.x + pl.y * s.centre.y + pl.z * s.centre.z + pl.w >= -s.radius;
        }
        if (inside) {
            return true;
        }
    }
    return false;
}

bool too_far(const CullParams& params, MeshMode mode, const Sphere& s) noexcept {
    const float limit = params.max_distance[static_cast<std::size_t>(mode)];
    if (!(limit > 0.0F)) {
        return false;
    }
    const float3 d = s.centre - params.eye;
    return dot(d, d) >= limit * limit;
}

bool too_small(const CullParams& params, const Sphere& s, float size) noexcept {
    if (!(params.size_reach > 0.0F)) {
        return false;
    }
    const float limit = size * params.size_reach;
    const float3 d = s.centre - params.eye;
    return dot(d, d) >= limit * limit;
}

bool visible(const CullParams& params, MeshMode mode, const Sphere& s, float size) noexcept {
    return !too_far(params, mode, s) && !too_small(params, s, size) && in_frusta(params, s);
}

float distance_fade(const CullParams& params, MeshMode mode, const Sphere& s) noexcept {
    const float limit = params.max_distance[static_cast<std::size_t>(mode)];
    if (!(limit > 0.0F) || !(params.fade_fraction > 0.0F)) {
        return 1.0F;
    }
    const float3 d = s.centre - params.eye;
    const float dist = std::sqrt(dot(d, d));
    return std::clamp((limit - dist) / (params.fade_fraction * limit), 0.0F, 1.0F);
}

float size_fade(const CullParams& params, const Sphere& s, float size) noexcept {
    const float limit = size * params.size_reach;
    if (!(limit > 0.0F)) {
        return 1.0F;
    }
    const float3 d = s.centre - params.eye;
    const float dist = std::sqrt(dot(d, d));
    return std::clamp((limit - dist) / (kSizeFadeFraction * limit), 0.0F, 1.0F);
}

CullResult cull_reference(std::span<const Instance> instances, std::span<const MeshMode> mesh_modes,
                          const CullParams& params) {
    CullResult r;
    for (std::size_t i = 0; i < instances.size(); ++i) {
        const MeshMode mode = mesh_modes[static_cast<std::size_t>(instances[i].mesh)];
        if (visible(params, mode, instances[i].sphere, instances[i].size)) {
            (mode == MeshMode::Unique ? r.unique : r.instanced)
                .push_back(static_cast<std::uint32_t>(i));
        }
    }
    return r;
}

CullResult cull_reference(const StressContent& content, const CullParams& params) {
    std::vector<MeshMode> modes;
    modes.reserve(content.meshes().size());
    for (const StressContent::Mesh& m : content.meshes()) {
        modes.push_back(m.mode);
    }
    return cull_reference(content.instances(), modes, params);
}

}  // namespace viper::render::stress
