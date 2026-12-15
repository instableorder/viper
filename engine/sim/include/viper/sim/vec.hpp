// Double-precision vectors and quaternions for sim state (DR-03: positions
// are ECEF doubles, never floats). Only +, -, *, / and sqrt, so results are
// bit-identical wherever IEEE 754 holds.
#pragma once

#include <viper/core/fp_guard.hpp>

#include <cmath>

namespace viper::sim {

struct Vec3 {
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;

    constexpr Vec3& operator+=(const Vec3& o) noexcept {
        x += o.x;
        y += o.y;
        z += o.z;
        return *this;
    }
    constexpr Vec3& operator-=(const Vec3& o) noexcept {
        x -= o.x;
        y -= o.y;
        z -= o.z;
        return *this;
    }
    constexpr Vec3& operator*=(double s) noexcept {
        x *= s;
        y *= s;
        z *= s;
        return *this;
    }

    friend constexpr Vec3 operator+(const Vec3& a, const Vec3& b) noexcept {
        return {a.x + b.x, a.y + b.y, a.z + b.z};
    }
    friend constexpr Vec3 operator-(const Vec3& a, const Vec3& b) noexcept {
        return {a.x - b.x, a.y - b.y, a.z - b.z};
    }
    friend constexpr Vec3 operator-(const Vec3& a) noexcept { return {-a.x, -a.y, -a.z}; }
    friend constexpr Vec3 operator*(const Vec3& a, double s) noexcept {
        return {a.x * s, a.y * s, a.z * s};
    }
    friend constexpr Vec3 operator*(double s, const Vec3& a) noexcept {
        return {s * a.x, s * a.y, s * a.z};
    }
    friend constexpr Vec3 operator/(const Vec3& a, double s) noexcept {
        return {a.x / s, a.y / s, a.z / s};
    }
    friend constexpr bool operator==(const Vec3&, const Vec3&) noexcept = default;
};

[[nodiscard]] constexpr double dot(const Vec3& a, const Vec3& b) noexcept {
    return a.x * b.x + a.y * b.y + a.z * b.z;
}

[[nodiscard]] constexpr Vec3 cross(const Vec3& a, const Vec3& b) noexcept {
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}

[[nodiscard]] constexpr double norm_squared(const Vec3& a) noexcept {
    return dot(a, a);
}
[[nodiscard]] inline double norm(const Vec3& a) noexcept {
    return std::sqrt(dot(a, a));
}
[[nodiscard]] inline Vec3 normalized(const Vec3& a) noexcept {
    return a / norm(a);
}

// Unit quaternion, Hamilton convention, w + xi + yj + zk. Attitude
// quaternions rotate body-frame vectors into the parent frame (ECEF).
struct Quat {
    double w = 1.0;
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;

    friend constexpr Quat operator*(const Quat& a, const Quat& b) noexcept {
        return {a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
                a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
                a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
                a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w};
    }
    friend constexpr bool operator==(const Quat&, const Quat&) noexcept = default;
};

[[nodiscard]] constexpr Quat conjugate(const Quat& q) noexcept {
    return {q.w, -q.x, -q.y, -q.z};
}

[[nodiscard]] inline Quat normalized(const Quat& q) noexcept {
    const double n = std::sqrt(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
    return {q.w / n, q.x / n, q.y / n, q.z / n};
}

// Rotate v by q (q v q*), expanded to avoid building the intermediate quaternions.
[[nodiscard]] constexpr Vec3 rotate(const Quat& q, const Vec3& v) noexcept {
    const Vec3 u{q.x, q.y, q.z};
    const Vec3 t = 2.0 * cross(u, v);
    return v + q.w * t + cross(u, t);
}

}  // namespace viper::sim
