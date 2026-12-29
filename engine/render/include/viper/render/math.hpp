// Small float vector and matrix types for the GPU side of the renderer.
//
// The sim works in ECEF doubles (DR-03). The renderer keeps positions in
// double until it has subtracted the eye position, then converts the
// camera-relative result to float: nothing large ever reaches the GPU.
//
// Matrices are column-major (GLSL layout) and act on column vectors.
#pragma once

#include <viper/sim/vec.hpp>

#include <array>
#include <cmath>
#include <cstddef>

namespace viper::render {

struct float2 {
    float x = 0.0F, y = 0.0F;
    friend constexpr bool operator==(const float2&, const float2&) noexcept = default;
};

struct float3 {
    float x = 0.0F, y = 0.0F, z = 0.0F;

    friend constexpr float3 operator+(float3 a, float3 b) noexcept {
        return {a.x + b.x, a.y + b.y, a.z + b.z};
    }
    friend constexpr float3 operator-(float3 a, float3 b) noexcept {
        return {a.x - b.x, a.y - b.y, a.z - b.z};
    }
    friend constexpr float3 operator*(float3 a, float s) noexcept {
        return {a.x * s, a.y * s, a.z * s};
    }
    friend constexpr float3 operator*(float s, float3 a) noexcept { return a * s; }
};

struct alignas(16) float4 {
    float x = 0.0F, y = 0.0F, z = 0.0F, w = 0.0F;
    friend constexpr bool operator==(const float4&, const float4&) noexcept = default;
};

[[nodiscard]] constexpr float dot(float3 a, float3 b) noexcept {
    return a.x * b.x + a.y * b.y + a.z * b.z;
}
[[nodiscard]] constexpr float3 cross(float3 a, float3 b) noexcept {
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
[[nodiscard]] inline float3 normalize(float3 a) noexcept {
    const float n = std::sqrt(dot(a, a));
    return n > 0.0F ? a * (1.0F / n) : a;
}
[[nodiscard]] constexpr float3 to_float(const sim::Vec3& v) noexcept {
    return {static_cast<float>(v.x), static_cast<float>(v.y), static_cast<float>(v.z)};
}
[[nodiscard]] constexpr float4 to_float4(const sim::Vec3& v, float w) noexcept {
    return {static_cast<float>(v.x), static_cast<float>(v.y), static_cast<float>(v.z), w};
}

// 3x3 rotation in double, rows are the target frame's axes expressed in the
// source frame (so m * v changes coordinates from source to target).
struct Mat3d {
    std::array<sim::Vec3, 3> r{sim::Vec3{1, 0, 0}, sim::Vec3{0, 1, 0}, sim::Vec3{0, 0, 1}};

    [[nodiscard]] constexpr sim::Vec3 operator*(const sim::Vec3& v) const noexcept {
        return {sim::dot(r[0], v), sim::dot(r[1], v), sim::dot(r[2], v)};
    }
    [[nodiscard]] constexpr Mat3d transposed() const noexcept {
        return {{sim::Vec3{r[0].x, r[1].x, r[2].x}, sim::Vec3{r[0].y, r[1].y, r[2].y},
                 sim::Vec3{r[0].z, r[1].z, r[2].z}}};
    }
    friend constexpr Mat3d operator*(const Mat3d& a, const Mat3d& b) noexcept {
        const Mat3d bt = b.transposed();
        Mat3d m;
        for (std::size_t i = 0; i < 3; ++i) {
            m.r[i] = {sim::dot(a.r[i], bt.r[0]), sim::dot(a.r[i], bt.r[1]),
                      sim::dot(a.r[i], bt.r[2])};
        }
        return m;
    }
};

// Rotation matrix of a unit quaternion (the matrix that does rotate(q, v)).
[[nodiscard]] inline Mat3d to_matrix(const sim::Quat& q) noexcept {
    const sim::Vec3 ex = sim::rotate(q, {1, 0, 0});
    const sim::Vec3 ey = sim::rotate(q, {0, 1, 0});
    const sim::Vec3 ez = sim::rotate(q, {0, 0, 1});
    return Mat3d{
        {sim::Vec3{ex.x, ey.x, ez.x}, sim::Vec3{ex.y, ey.y, ez.y}, sim::Vec3{ex.z, ey.z, ez.z}}};
}

// Column-major 4x4 float matrix.
struct alignas(16) float4x4 {
    std::array<float, 16> m{1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};

    [[nodiscard]] constexpr float& at(int row, int col) noexcept {
        return m[(static_cast<std::size_t>(col) * 4) + static_cast<std::size_t>(row)];
    }
    [[nodiscard]] constexpr float at(int row, int col) const noexcept {
        return m[(static_cast<std::size_t>(col) * 4) + static_cast<std::size_t>(row)];
    }
    friend constexpr float4x4 operator*(const float4x4& a, const float4x4& b) noexcept {
        float4x4 r;
        for (int i = 0; i < 4; ++i) {
            for (int j = 0; j < 4; ++j) {
                float s = 0.0F;
                for (int k = 0; k < 4; ++k) {
                    s += a.at(i, k) * b.at(k, j);
                }
                r.at(i, j) = s;
            }
        }
        return r;
    }
};

// A rotation (and optional translation) as a 4x4 float matrix.
[[nodiscard]] inline float4x4 to_float4x4(const Mat3d& rot, float3 translation = {}) noexcept {
    float4x4 f;
    for (int i = 0; i < 3; ++i) {
        const sim::Vec3& row = rot.r[static_cast<std::size_t>(i)];
        f.at(i, 0) = static_cast<float>(row.x);
        f.at(i, 1) = static_cast<float>(row.y);
        f.at(i, 2) = static_cast<float>(row.z);
    }
    f.at(0, 3) = translation.x;
    f.at(1, 3) = translation.y;
    f.at(2, 3) = translation.z;
    return f;
}

// Field of view as tangents of the four half-angles (all positive for a
// view that contains its axis), as OpenXR reports them per eye.
struct Fov {
    double left = 1.0, right = 1.0, up = 0.6, down = 0.6;

    [[nodiscard]] static Fov symmetric(double vertical_rad, double aspect) noexcept {
        const double tv = std::tan(vertical_rad * 0.5);
        return {tv * aspect, tv * aspect, tv, tv};
    }
};

// Reverse-Z projection with an infinite far plane, for a camera frame with
// x right, y down and z forward (Vulkan clip space: y down, depth 0..1).
// Depth is near / z: 1 at the near plane, approaching 0 at infinity, so the
// float depth buffer keeps its precision far away (clear to 0, test GREATER).
[[nodiscard]] inline float4x4 reverse_z_infinite(const Fov& f, double near_m) noexcept {
    float4x4 p{};
    p.m.fill(0.0F);
    const double w = f.left + f.right;
    const double h = f.up + f.down;
    p.at(0, 0) = static_cast<float>(2.0 / w);
    p.at(0, 2) = static_cast<float>(-(f.right - f.left) / w);
    p.at(1, 1) = static_cast<float>(2.0 / h);
    p.at(1, 2) = static_cast<float>(-(f.down - f.up) / h);
    p.at(2, 3) = static_cast<float>(near_m);
    p.at(3, 2) = 1.0F;
    return p;
}

}  // namespace viper::render
