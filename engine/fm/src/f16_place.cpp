// Starting states of the F-16: trimmed in the air, or settled on its wheels.
#include "f16_internal.hpp"

#include <limits>

namespace viper::fm {

using namespace detail;

bool F16::place_in_air(double lat, double lon, double altitude, double heading, double tas,
                       const Atmosphere& atm, double fuel_fraction, double gamma) {
    fuel_ = std::clamp(fuel_fraction, 0.0, 1.0) * data_->mass.fuel_max;
    gear_pos_ = 0.0;
    sb_pos_ = 0.0;
    on_ground_ = false;
    failed_ = false;
    time_ = 0.0;
    const MassProperties m = mass();
    const Air air = isa(altitude, atm.delta_temperature);
    const double qbar = 0.5 * air.density * tas * tas;
    const double mach = tas / air.sound_speed;
    const F16Geometry& g = data_->aero->geometry();
    const double qs = qbar * g.wing_area;
    const Vec3 p0 = geo::to_ecef({sim::radians(lat), sim::radians(lon), sim::metres(altitude)});
    const double grav = sim::norm(geo::gravity_ecef(p0));
    const double stores =
        qbar * store_drag(data_->stores, stores_, mach).area;  // N, as in forces()

    auto coeffs = [&](double alpha, double dh) {
        AeroInput in;
        in.alpha_deg = alpha;
        in.airspeed = tas;
        in.mach = mach;
        in.dh_deg = dh;
        in.dlef_deg = flcs_.lef_steady(alpha, qbar, air.pressure);
        in.dtef_deg = flcs_.tef_command(qbar, air.pressure, false);
        in.xcg = m.xcg;
        return data_->aero->evaluate(in);
    };
    // Pitch trim for a given alpha: bisection on dh (Cm falls with dh).
    auto dh_for = [&](double alpha) {
        double lo = -25.0, hi = 25.0;
        if (coeffs(alpha, lo).cm < 0.0 || coeffs(alpha, hi).cm > 0.0) {
            return std::numeric_limits<double>::quiet_NaN();
        }
        for (int i = 0; i < 60; ++i) {
            const double mid = 0.5 * (lo + hi);
            (coeffs(alpha, mid).cm > 0.0 ? lo : hi) = mid;
        }
        return 0.5 * (lo + hi);
    };
    // Normal-force balance: qS CZ + m g cos(theta) = 0 with theta = alpha + gamma.
    auto z_residual = [&](double alpha) {
        const double dh = dh_for(alpha);
        if (std::isnan(dh)) {
            return std::numeric_limits<double>::quiet_NaN();
        }
        return qs * coeffs(alpha, dh).cz - stores * dm::sin(alpha * kRad) +
               m.m * grav * dm::cos((alpha + gamma * kDeg) * kRad);
    };
    double lo = -5.0, hi = 25.0;
    double r_lo = z_residual(lo), r_hi = z_residual(hi);
    // Supersonic, the aerodynamic centre is so far aft that the stabilator
    // cannot hold the ends of the range: search inside the angles it can hold.
    while (std::isnan(r_hi) && hi > 1.0) {
        hi -= 1.0;
        r_hi = z_residual(hi);
    }
    while (std::isnan(r_lo) && lo < -1.0) {
        lo += 1.0;
        r_lo = z_residual(lo);
    }
    if (std::isnan(r_lo) || std::isnan(r_hi) || r_lo < 0.0 || r_hi > 0.0) {
        return false;
    }
    for (int i = 0; i < 60; ++i) {
        const double mid = 0.5 * (lo + hi);
        const double r = z_residual(mid);
        if (std::isnan(r)) {
            return false;
        }
        (r > 0.0 ? lo : hi) = mid;
    }
    const double alpha = 0.5 * (lo + hi);
    const double dh = dh_for(alpha);
    const double theta = alpha * kRad + gamma;
    const double thrust =
        m.m * grav * dm::sin(theta) - qs * coeffs(alpha, dh).cx + stores * dm::cos(alpha * kRad);

    // Engine power for that thrust, then the throttle for that power.
    double plo = 0.0, phi = 100.0;
    engine_.reset(0.0);
    if (engine_.thrust(mach, altitude, air) > thrust) {
        trim_throttle_ = 0.0;
    } else {
        engine_.reset(1.0);
        if (engine_.thrust(mach, altitude, air) < thrust) {
            return false;
        }
        for (int i = 0; i < 60; ++i) {
            const double mid = 0.5 * (plo + phi);
            const double t = mid <= 50.0
                                 ? mid / 50.0 * F16Engine::kMilitaryThrottle
                                 : F16Engine::kMilitaryThrottle +
                                       (mid - 50.0) / 50.0 * (1.0 - F16Engine::kMilitaryThrottle);
            engine_.reset(t);
            (engine_.thrust(mach, altitude, air) < thrust ? plo : phi) = mid;
        }
        const double p = 0.5 * (plo + phi);
        trim_throttle_ = p <= 50.0 ? p / 50.0 * F16Engine::kMilitaryThrottle
                                   : F16Engine::kMilitaryThrottle +
                                         (p - 50.0) / 50.0 * (1.0 - F16Engine::kMilitaryThrottle);
    }
    engine_.reset(trim_throttle_);

    s_.position = p0;
    s_.attitude = attitude_from_euler(lat, lon, heading, theta, 0.0);
    const Vec3 v_body{tas * dm::cos(alpha * kRad), 0.0, tas * dm::sin(alpha * kRad)};
    const geo::NedFrame f = geo::ned_frame(sim::radians(lat), sim::radians(lon));
    s_.velocity = to_ecef(s_.attitude, v_body) + ned_to_ecef(f, atm.wind_ned);
    s_.omega = to_body(s_.attitude, kEarthOmega);

    const AeroCoefficients ac = coeffs(alpha, dh);
    specific_force_ =
        Vec3{qs * ac.cx - stores * dm::cos(alpha * kRad) + engine_.thrust(mach, altitude, air), 0.0,
             qs * ac.cz - stores * dm::sin(alpha * kRad)} /
        m.m;
    FlcsSensors fs;
    fs.alpha_deg = alpha;
    fs.an_g = -specific_force_.z / kG0;
    fs.qbar = qbar;
    fs.ps = air.pressure;
    flcs_.reset(fs, dh);
    return true;
}

void F16::place_on_ground(double lat, double lon, double heading, const Terrain& terrain,
                          double throttle, double fuel_fraction) {
    fuel_ = std::clamp(fuel_fraction, 0.0, 1.0) * data_->mass.fuel_max;
    gear_pos_ = 1.0;
    sb_pos_ = 0.0;
    failed_ = false;
    time_ = 0.0;
    // Start with the wheels just touching, then let the struts settle.
    Vec3 up;
    const Vec3 surface = geo::to_ecef({sim::radians(lat), sim::radians(lon), sim::metres(0.0)});
    const double h0 = terrain.height_above(surface, up);
    const double elevation = -h0;
    s_.position = geo::to_ecef({sim::radians(lat), sim::radians(lon),
                                sim::metres(elevation + data_->gear.wheels[0].z - 0.05)});
    s_.attitude = attitude_from_euler(lat, lon, heading, 0.0, 0.0);
    s_.velocity = {};
    s_.omega = to_body(s_.attitude, kEarthOmega);
    engine_.reset(throttle);
    FlcsSensors fs;
    fs.qbar = 0.0;
    flcs_.reset(fs, 0.0, true);
    specific_force_ = {0.0, 0.0, -kG0};
    on_ground_ = true;
    settle_on_ground(terrain, throttle);
}

void F16::settle_on_ground(const Terrain& terrain, double throttle) {
    Controls c;
    c.brake_left = c.brake_right = 1.0;
    c.throttle = throttle;
    const Atmosphere calm;
    for (int i = 0; i < 1600; ++i) {
        step(c, terrain, calm);  // 4 s
    }
    s_.velocity = {};
    s_.omega = to_body(s_.attitude, kEarthOmega);
    time_ = 0.0;
}

void F16::come_to_rest(const Vec3& position) {
    s_.position = position;
    s_.velocity = {};
    s_.omega = to_body(s_.attitude, kEarthOmega);
    specific_force_ = {0.0, 0.0, -kG0};
    engine_.reset(0.0);
}

}  // namespace viper::fm
