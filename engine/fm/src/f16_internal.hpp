// Shared by the F-16 source files: frame helpers and air data. Not part of
// the public interface.
#pragma once

#include <viper/core/dmath.hpp>
#include <viper/fm/f16.hpp>
#include <viper/sim/geo.hpp>
#include <viper/sim/units.hpp>

#include <algorithm>
#include <cmath>

namespace viper::fm::detail {

namespace dm = core::dm;
namespace geo = sim::geo;

inline constexpr double kDeg = 57.29577951308232;  // degrees per radian
inline constexpr double kRad = 1.0 / kDeg;
inline const Vec3 kEarthOmega{0.0, 0.0, geo::kEarthRate};  // ECEF

inline Quat axis_angle(const Vec3& axis, double angle) {
    const double h = 0.5 * angle;
    const double s = dm::sin(h);
    return {dm::cos(h), axis.x * s, axis.y * s, axis.z * s};
}

// Quaternion for the rotation whose matrix has the columns cx, cy, cz.
inline Quat from_columns(const Vec3& cx, const Vec3& cy, const Vec3& cz) {
    const double m00 = cx.x, m10 = cx.y, m20 = cx.z;
    const double m01 = cy.x, m11 = cy.y, m21 = cy.z;
    const double m02 = cz.x, m12 = cz.y, m22 = cz.z;
    const double tr = m00 + m11 + m22;
    Quat q;
    if (tr > 0.0) {
        const double s = 2.0 * std::sqrt(tr + 1.0);
        q = {0.25 * s, (m21 - m12) / s, (m02 - m20) / s, (m10 - m01) / s};
    } else if (m00 > m11 && m00 > m22) {
        const double s = 2.0 * std::sqrt(1.0 + m00 - m11 - m22);
        q = {(m21 - m12) / s, 0.25 * s, (m01 + m10) / s, (m02 + m20) / s};
    } else if (m11 > m22) {
        const double s = 2.0 * std::sqrt(1.0 + m11 - m00 - m22);
        q = {(m02 - m20) / s, (m01 + m10) / s, 0.25 * s, (m12 + m21) / s};
    } else {
        const double s = 2.0 * std::sqrt(1.0 + m22 - m00 - m11);
        q = {(m10 - m01) / s, (m02 + m20) / s, (m12 + m21) / s, 0.25 * s};
    }
    return sim::normalized(q);
}

inline Vec3 to_body(const Quat& q, const Vec3& v) {
    return sim::rotate(sim::conjugate(q), v);
}
inline Vec3 to_ecef(const Quat& q, const Vec3& v) {
    return sim::rotate(q, v);
}

inline geo::NedFrame ned_at(const Vec3& p, geo::Geodetic* out = nullptr) {
    const geo::Geodetic g = geo::to_geodetic(p);
    if (out) {
        *out = g;
    }
    return geo::ned_frame(g.latitude, g.longitude);
}

inline Vec3 ned_to_ecef(const geo::NedFrame& f, const Vec3& v) {
    return f.north * v.x + f.east * v.y + f.down * v.z;
}

struct AirData {
    Vec3 v_body;  // air-relative velocity, body axes
    double tas, alpha, beta, mach, qbar, ps, altitude;
    Air air;
};

inline AirData air_data(const BodyState& s, const Atmosphere& atm) {
    geo::Geodetic g;
    const geo::NedFrame f = ned_at(s.position, &g);
    AirData d{};
    d.altitude = g.height.si() - atm.geoid_undulation;
    d.air = isa(d.altitude, atm.delta_temperature);
    const Vec3 wind = ned_to_ecef(f, atm.wind_ned);
    d.v_body = to_body(s.attitude, s.velocity - wind);
    d.tas = sim::norm(d.v_body);
    d.alpha = dm::atan2(d.v_body.z, d.v_body.x);
    d.beta = d.tas > 1e-6 ? dm::asin(std::clamp(d.v_body.y / d.tas, -1.0, 1.0)) : 0.0;
    d.mach = d.tas / d.air.sound_speed;
    d.qbar = 0.5 * d.air.density * d.tas * d.tas;
    d.ps = d.air.pressure;
    return d;
}

}  // namespace viper::fm::detail
