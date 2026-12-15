// WGS-84 coordinates (DR-03).
//
// The sim stores positions as ECEF doubles. Geodetic coordinates (latitude,
// longitude, ellipsoid height) and local NED frames are derived from them when
// needed. Heights here are always above the WGS-84 ellipsoid; orthometric
// heights from terrain data are converted at bake time (M4).
//
// All trig goes through core::dm, so conversions are bit-identical across
// platforms. Iteration counts are fixed, never "until converged", for the
// same reason.
#pragma once

#include <viper/core/dmath.hpp>
#include <viper/sim/units.hpp>
#include <viper/sim/vec.hpp>

namespace viper::sim::geo {

// WGS-84 defining constants (NGA.STND.0036).
inline constexpr double kSemiMajor = 6378137.0;             // a, metres
inline constexpr double kFlattening = 1.0 / 298.257223563;  // f
inline constexpr double kGM = 3.986004418e14;               // m^3/s^2
inline constexpr double kEarthRate = 7.292115e-5;           // omega, rad/s
inline constexpr double kJ2 = 1.082629821313e-3;            // dynamic form factor
inline constexpr double kSemiMinor = kSemiMajor * (1.0 - kFlattening);
inline constexpr double kE2 = kFlattening * (2.0 - kFlattening);  // first eccentricity squared

struct Geodetic {
    Angle latitude;   // positive north
    Angle longitude;  // positive east
    Length height;    // above the WGS-84 ellipsoid
};

// Local north-east-down frame at a point, as ECEF unit vectors.
struct NedFrame {
    Vec3 north;
    Vec3 east;
    Vec3 down;
};

[[nodiscard]] inline Vec3 to_ecef(const Geodetic& g) noexcept {
    const double sl = core::dm::sin(g.latitude.si());
    const double cl = core::dm::cos(g.latitude.si());
    const double so = core::dm::sin(g.longitude.si());
    const double co = core::dm::cos(g.longitude.si());
    const double n = kSemiMajor / std::sqrt(1.0 - kE2 * sl * sl);  // prime vertical radius
    const double h = g.height.si();
    return {(n + h) * cl * co, (n + h) * cl * so, (n * (1.0 - kE2) + h) * sl};
}

// Iterative inverse (Bowring start, five fixed iterations): well below 1 mm
// from the surface to orbit, and stable at the poles.
[[nodiscard]] inline Geodetic to_geodetic(const Vec3& p) noexcept {
    const double lon = core::dm::atan2(p.y, p.x);
    const double r = std::sqrt(p.x * p.x + p.y * p.y);
    double lat = core::dm::atan2(p.z, r * (1.0 - kE2));
    double h = 0.0;
    for (int i = 0; i < 5; ++i) {
        const double sl = core::dm::sin(lat);
        const double cl = core::dm::cos(lat);
        const double n = kSemiMajor / std::sqrt(1.0 - kE2 * sl * sl);
        h = r * cl + p.z * sl - kSemiMajor * std::sqrt(1.0 - kE2 * sl * sl);
        lat = core::dm::atan2(p.z, r * (1.0 - kE2 * n / (n + h)));
    }
    const double sl = core::dm::sin(lat);
    const double cl = core::dm::cos(lat);
    h = r * cl + p.z * sl - kSemiMajor * std::sqrt(1.0 - kE2 * sl * sl);
    return {radians(lat), radians(lon), metres(h)};
}

[[nodiscard]] inline NedFrame ned_frame(Angle latitude, Angle longitude) noexcept {
    const double sl = core::dm::sin(latitude.si());
    const double cl = core::dm::cos(latitude.si());
    const double so = core::dm::sin(longitude.si());
    const double co = core::dm::cos(longitude.si());
    return {
        {-sl * co, -sl * so, cl},
        {-so, co, 0.0},
        {-cl * co, -cl * so, -sl},
    };
}

// Gravitation (attraction only) with the J2 term, in ECEF, m/s^2.
[[nodiscard]] inline Vec3 gravitation_ecef(const Vec3& p) noexcept {
    const double r2 = norm_squared(p);
    const double r = std::sqrt(r2);
    const double z2 = (p.z * p.z) / r2;
    const double k = 1.5 * kJ2 * (kSemiMajor * kSemiMajor) / r2;
    const double gm_r3 = kGM / (r2 * r);
    return {-gm_r3 * p.x * (1.0 - k * (5.0 * z2 - 1.0)),
            -gm_r3 * p.y * (1.0 - k * (5.0 * z2 - 1.0)),
            -gm_r3 * p.z * (1.0 - k * (5.0 * z2 - 3.0))};
}

// Apparent gravity in the rotating ECEF frame: gravitation plus centrifugal.
// The Coriolis term depends on velocity and belongs in the integrator.
[[nodiscard]] inline Vec3 gravity_ecef(const Vec3& p) noexcept {
    const double w2 = kEarthRate * kEarthRate;
    return gravitation_ecef(p) + Vec3{w2 * p.x, w2 * p.y, 0.0};
}

// Coriolis acceleration -2 omega x v for a velocity in the rotating ECEF frame.
[[nodiscard]] constexpr Vec3 coriolis_ecef(const Vec3& v) noexcept {
    return {2.0 * kEarthRate * v.y, -2.0 * kEarthRate * v.x, 0.0};
}

}  // namespace viper::sim::geo
