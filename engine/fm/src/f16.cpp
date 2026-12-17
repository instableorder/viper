#include <viper/core/dmath.hpp>
#include <viper/fm/f16.hpp>
#include <viper/sim/geo.hpp>
#include <viper/sim/units.hpp>

#include <algorithm>
#include <cmath>
#include <limits>
#include <type_traits>

namespace viper::fm {
namespace {

namespace dm = core::dm;
namespace geo = sim::geo;

constexpr double kDeg = 57.29577951308232;  // degrees per radian
constexpr double kRad = 1.0 / kDeg;
const Vec3 kEarthOmega{0.0, 0.0, geo::kEarthRate};  // ECEF
// Speed-brake actuation rate (assumption: about 1.5 s to full travel).
constexpr double kSpeedBrakeRate = 40.0;
// Bump stop beyond full strut travel, times the strut spring rate.
constexpr double kBumpStop = 20.0;

Quat axis_angle(const Vec3& axis, double angle) {
    const double h = 0.5 * angle;
    const double s = dm::sin(h);
    return {dm::cos(h), axis.x * s, axis.y * s, axis.z * s};
}

// Quaternion for the rotation whose matrix has the columns cx, cy, cz.
Quat from_columns(const Vec3& cx, const Vec3& cy, const Vec3& cz) {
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

Vec3 to_body(const Quat& q, const Vec3& v) {
    return sim::rotate(sim::conjugate(q), v);
}
Vec3 to_ecef(const Quat& q, const Vec3& v) {
    return sim::rotate(q, v);
}

geo::NedFrame ned_at(const Vec3& p, geo::Geodetic* out = nullptr) {
    const geo::Geodetic g = geo::to_geodetic(p);
    if (out) {
        *out = g;
    }
    return geo::ned_frame(g.latitude, g.longitude);
}

Vec3 ned_to_ecef(const geo::NedFrame& f, const Vec3& v) {
    return f.north * v.x + f.east * v.y + f.down * v.z;
}

struct AirData {
    Vec3 v_body;  // air-relative velocity, body axes
    double tas, alpha, beta, mach, qbar, ps, altitude;
    Air air;
};

AirData air_data(const BodyState& s, const Atmosphere& atm) {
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

}  // namespace

Quat attitude_from_euler(double lat, double lon, double heading, double pitch, double roll) {
    const geo::NedFrame f = geo::ned_frame(sim::radians(lat), sim::radians(lon));
    const Quat ned_to_ecef_q = from_columns(f.north, f.east, f.down);
    const Quat body_to_ned =
        axis_angle({0, 0, 1}, heading) * axis_angle({0, 1, 0}, pitch) * axis_angle({1, 0, 0}, roll);
    return sim::normalized(ned_to_ecef_q * body_to_ned);
}

F16::F16(const std::filesystem::path& data_fm)
    : aero_(data_fm), flcs_(data_fm, kStep), engine_(data_fm) {
    const auto est = data_fm / "estimated";
    const auto gear = load_constants(est / "f16_gear.csv");
    const double nose_x = constant(gear, "nose_x");
    const double main_x = constant(gear, "main_x");
    const double main_y = constant(gear, "main_y");
    const double z = constant(gear, "gear_z");
    wheels_[0] = {nose_x, 0.0, z, constant(gear, "nose_k"), constant(gear, "nose_c"), false, true};
    wheels_[1] = {main_x, -main_y, z, constant(gear, "main_k"), constant(gear, "main_c"),
                  true,   false};
    wheels_[2] = {main_x, main_y, z, constant(gear, "main_k"), constant(gear, "main_c"),
                  true,   false};
    stroke_ = constant(gear, "stroke");
    mu_roll_ = constant(gear, "mu_roll");
    mu_brake_ = constant(gear, "mu_brake");
    mu_side_ = constant(gear, "mu_side");
    slip_ = constant(gear, "slip_speed");
    nws_max_ = constant(gear, "nws_max");
    transit_ = constant(gear, "transit_time");

    const auto mass = load_constants(est / "f16_block50_mass.csv");
    empty_mass_ = constant(mass, "empty_mass") + constant(mass, "pilot_and_gear");
    fuel_max_ = constant(mass, "internal_fuel");
    ref_mass_ = constant(mass, "inertia_ref_mass");
    cg_full_ = constant(mass, "cg_full_fuel");
    cg_empty_ = constant(mass, "cg_no_fuel");
    const auto t1 = load_constants(data_fm / "tp1538" / "table1_mass_geometry.csv");
    ixx_ = constant(t1, "Ixx");
    iyy_ = constant(t1, "Iyy");
    izz_ = constant(t1, "Izz");
    ixz_ = constant(t1, "Ixz");
    fuel_ = fuel_max_;
}

F16::Mass F16::mass() const noexcept {
    Mass m{};
    m.m = empty_mass_ + fuel_;
    // Inertia scaled with mass from the TP-1538 airplane (estimated).
    const double k = m.m / ref_mass_;
    m.ixx = ixx_ * k;
    m.iyy = iyy_ * k;
    m.izz = izz_ * k;
    m.ixz = ixz_ * k;
    const double f = fuel_max_ > 0.0 ? std::clamp(fuel_ / fuel_max_, 0.0, 1.0) : 0.0;
    m.xcg = cg_empty_ + (cg_full_ - cg_empty_) * f;
    m.cg_aft = (m.xcg - aero_.geometry().xcg_ref) * aero_.geometry().mac;
    return m;
}

F16::Forces F16::forces(const BodyState& s, const Mass& m, const Controls& c,
                        const Terrain& terrain, const Atmosphere& atm, double steer_deg) const {
    Forces out;
    const AirData ad = air_data(s, atm);
    const F16Geometry& g = aero_.geometry();
    const Surfaces& sf = flcs_.surfaces();
    const Vec3 w_rel = s.omega - to_body(s.attitude, kEarthOmega);

    // Aerodynamics (TP-1538 build-up)
    AeroInput in;
    in.alpha_deg = ad.alpha * kDeg;
    in.beta_deg = ad.beta * kDeg;
    in.airspeed = ad.tas;
    in.mach = ad.mach;
    in.qbar = ad.qbar;
    in.p = w_rel.x;
    in.q = w_rel.y;
    in.r = w_rel.z;
    in.dh_deg = sf.dh;
    in.da_deg = sf.da;
    in.dr_deg = sf.dr;
    in.dlef_deg = sf.dlef;
    in.dtef_deg = sf.dtef;
    in.dsb_deg = sb_pos_;
    in.xcg = m.xcg;
    in.gear_down = gear_pos_;
    const AeroCoefficients ac = aero_.evaluate(in);
    const double qs = ad.qbar * g.wing_area;
    out.force = {qs * ac.cx, qs * ac.cy, qs * ac.cz};
    out.moment = {qs * g.span * ac.cl, qs * g.mac * ac.cm, qs * g.span * ac.cn};

    // Thrust along the body x axis through the CG (as in TP-1538)
    out.force.x += engine_.thrust(ad.mach, ad.altitude);

    // Landing gear
    if (gear_pos_ >= 1.0) {
        for (const Wheel& w : wheels_) {
            const Vec3 r_b{w.x + m.cg_aft, w.y, w.z};
            const Vec3 p = s.position + to_ecef(s.attitude, r_b);
            Vec3 up;
            const double h = terrain.height_above(p, up);
            if (h >= 0.0) {
                continue;
            }
            const double comp = -h;
            const Vec3 v_p = s.velocity + to_ecef(s.attitude, sim::cross(w_rel, r_b));
            const double comp_rate = -sim::dot(v_p, up);
            double n = w.k * comp + w.c * comp_rate;
            if (comp > stroke_) {
                n += kBumpStop * w.k * (comp - stroke_);
            }
            n = std::max(n, 0.0);
            if (n <= 0.0) {
                continue;
            }
            out.on_ground = true;
            // Wheel plane on the ground: body x turned by the steering angle.
            const double st = w.steered ? steer_deg * kRad : 0.0;
            const Vec3 fwd_b{dm::cos(st), dm::sin(st), 0.0};
            Vec3 fwd = to_ecef(s.attitude, fwd_b);
            fwd = sim::normalized(fwd - up * sim::dot(fwd, up));
            const Vec3 side = sim::cross(up, fwd) * -1.0;  // to the right of the wheel
            const double v_long = sim::dot(v_p, fwd);
            const double v_lat = sim::dot(v_p, side);
            double mu_long = mu_roll_;
            if (w.braked) {
                const double brake = w.y < 0.0 ? c.brake_left : c.brake_right;
                mu_long += std::clamp(brake, 0.0, 1.0) * (mu_brake_ - mu_roll_);
            }
            const double f_long = -mu_long * n * std::clamp(v_long / slip_, -1.0, 1.0);
            const double f_lat = -mu_side_ * n * std::clamp(v_lat / slip_, -1.0, 1.0);
            const Vec3 f_ecef = up * n + fwd * f_long + side * f_lat;
            const Vec3 f_b = to_body(s.attitude, f_ecef);
            out.force += f_b;
            out.moment += sim::cross(r_b, f_b);
        }
    }
    return out;
}

F16::Deriv F16::derivative(const BodyState& s, const Mass& m, const Controls& c,
                           const Terrain& terrain, const Atmosphere& atm, double steer_deg) const {
    const Forces f = forces(s, m, c, terrain, atm, steer_deg);
    Deriv d;
    d.dpos = s.velocity;
    d.dvel = to_ecef(s.attitude, f.force / m.m) + geo::gravity_ecef(s.position) +
             geo::coriolis_ecef(s.velocity);
    // q' = 1/2 q (0, w_body) - 1/2 (0, w_earth) q
    const Quat wq{0.0, s.omega.x, s.omega.y, s.omega.z};
    const Quat eq{0.0, kEarthOmega.x, kEarthOmega.y, kEarthOmega.z};
    const Quat a = s.attitude * wq;
    const Quat b = eq * s.attitude;
    d.datt = {0.5 * (a.w - b.w), 0.5 * (a.x - b.x), 0.5 * (a.y - b.y), 0.5 * (a.z - b.z)};
    // Euler's equations with Ixz and the engine's angular momentum along x.
    const Vec3& w = s.omega;
    const Vec3 iw{m.ixx * w.x - m.ixz * w.z, m.iyy * w.y, m.izz * w.z - m.ixz * w.x};
    const Vec3 h = iw + Vec3{engine_.angular_momentum(), 0.0, 0.0};
    const Vec3 rhs = f.moment - sim::cross(w, h);
    const double det = m.ixx * m.izz - m.ixz * m.ixz;
    d.domega = {(m.izz * rhs.x + m.ixz * rhs.z) / det, rhs.y / m.iyy,
                (m.ixz * rhs.x + m.ixx * rhs.z) / det};
    return d;
}

FlcsSensors F16::sensors(const Atmosphere& atm) const {
    const AirData ad = air_data(s_, atm);
    const Vec3 w_rel = s_.omega - to_body(s_.attitude, kEarthOmega);
    FlcsSensors fs;
    fs.alpha_deg = ad.alpha * kDeg;
    fs.p_dps = w_rel.x * kDeg;
    fs.q_dps = w_rel.y * kDeg;
    fs.r_dps = w_rel.z * kDeg;
    fs.an_g = -specific_force_.z / kG0;
    fs.ay_g = specific_force_.y / kG0;
    fs.qbar = ad.qbar;
    fs.ps = ad.ps;
    return fs;
}

void F16::step(const Controls& c, const Terrain& terrain, const Atmosphere& atm) {
    // Flight controls, engine, gear and speed brake: sampled once per step.
    FlcsPilot pilot;
    pilot.pitch_force =
        c.pitch >= 0.0 ? c.pitch * F16Flcs::kPitchForceAft : c.pitch * F16Flcs::kPitchForceFwd;
    pilot.roll_force = c.roll * F16Flcs::kRollForce;
    pilot.pedal_force = c.yaw * F16Flcs::kPedalForce;
    pilot.pitch_trim = c.pitch_trim;
    pilot.roll_trim = c.roll_trim;
    pilot.yaw_trim = c.yaw_trim;
    pilot.gear_handle_down = c.gear_down || on_ground_;
    flcs_.set_weight_on_wheels(on_ground_);
    flcs_.step(pilot, sensors(atm));
    engine_.step(c.throttle, kStep);
    const double gear_target = (c.gear_down || on_ground_) ? 1.0 : 0.0;
    gear_pos_ = std::clamp(
        gear_pos_ + std::clamp(gear_target - gear_pos_, -kStep / transit_, kStep / transit_), 0.0,
        1.0);
    const double sb_target = c.speed_brake ? 60.0 : 0.0;
    sb_pos_ = std::clamp(sb_pos_ + std::clamp(sb_target - sb_pos_, -kSpeedBrakeRate * kStep,
                                              kSpeedBrakeRate * kStep),
                         0.0, 60.0);
    const double steer =
        (c.nosewheel_steering && on_ground_) ? std::clamp(c.yaw, -1.0, 1.0) * nws_max_ : 0.0;

    // RK4 on the rigid body.
    const Mass m = mass();
    const double h = kStep;
    auto add = [](const BodyState& s, const Deriv& d, double k) {
        BodyState o = s;
        o.position += d.dpos * k;
        o.velocity += d.dvel * k;
        o.attitude = {s.attitude.w + d.datt.w * k, s.attitude.x + d.datt.x * k,
                      s.attitude.y + d.datt.y * k, s.attitude.z + d.datt.z * k};
        o.omega += d.domega * k;
        return o;
    };
    const Deriv k1 = derivative(s_, m, c, terrain, atm, steer);
    const Deriv k2 = derivative(add(s_, k1, 0.5 * h), m, c, terrain, atm, steer);
    const Deriv k3 = derivative(add(s_, k2, 0.5 * h), m, c, terrain, atm, steer);
    const Deriv k4 = derivative(add(s_, k3, h), m, c, terrain, atm, steer);
    const double w6 = h / 6.0;
    BodyState n = s_;
    n.position += (k1.dpos + 2.0 * k2.dpos + 2.0 * k3.dpos + k4.dpos) * w6;
    n.velocity += (k1.dvel + 2.0 * k2.dvel + 2.0 * k3.dvel + k4.dvel) * w6;
    n.attitude = sim::normalized(
        Quat{s_.attitude.w + (k1.datt.w + 2.0 * k2.datt.w + 2.0 * k3.datt.w + k4.datt.w) * w6,
             s_.attitude.x + (k1.datt.x + 2.0 * k2.datt.x + 2.0 * k3.datt.x + k4.datt.x) * w6,
             s_.attitude.y + (k1.datt.y + 2.0 * k2.datt.y + 2.0 * k3.datt.y + k4.datt.y) * w6,
             s_.attitude.z + (k1.datt.z + 2.0 * k2.datt.z + 2.0 * k3.datt.z + k4.datt.z) * w6});
    n.omega += (k1.domega + 2.0 * k2.domega + 2.0 * k3.domega + k4.domega) * w6;
    s_ = n;

    // Fuel burn moves the CG (mass() reads fuel_).
    const AirData ad = air_data(s_, atm);
    fuel_ = std::max(0.0, fuel_ - engine_.fuel_flow(ad.mach, ad.altitude) * kStep);
    if (fuel_ <= 0.0) {
        engine_.reset(0.0);  // flame-out: no thrust model for windmilling yet
    }

    const Mass m2 = mass();
    const Forces f = forces(s_, m2, c, terrain, atm, steer);
    specific_force_ = f.force / m2.m;
    on_ground_ = f.on_ground;
    time_ += kStep;
}

FlightData F16::flight_data(const Atmosphere& atm) const {
    FlightData d;
    geo::Geodetic g;
    const geo::NedFrame f = ned_at(s_.position, &g);
    d.latitude = g.latitude.si();
    d.longitude = g.longitude.si();
    d.altitude = g.height.si() - atm.geoid_undulation;
    const Vec3 xb = to_ecef(s_.attitude, {1, 0, 0});
    const Vec3 yb = to_ecef(s_.attitude, {0, 1, 0});
    const Vec3 zb = to_ecef(s_.attitude, {0, 0, 1});
    d.heading = dm::atan2(sim::dot(xb, f.east), sim::dot(xb, f.north));
    if (d.heading < 0.0) {
        d.heading += 2.0 * dm::kPi;
    }
    d.pitch = dm::asin(std::clamp(-sim::dot(xb, f.down), -1.0, 1.0));
    d.roll = dm::atan2(sim::dot(yb, f.down), sim::dot(zb, f.down));
    const AirData ad = air_data(s_, atm);
    d.alpha_deg = ad.alpha * kDeg;
    d.beta_deg = ad.beta * kDeg;
    d.tas = ad.tas;
    d.mach = ad.mach;
    d.qbar = ad.qbar;
    // Calibrated airspeed from impact pressure (subsonic and Rayleigh pitot).
    const double mach = ad.mach;
    double qc = 0.0;
    if (mach < 1.0) {
        qc = ad.ps * (dm::pow(1.0 + 0.2 * mach * mach, 3.5) - 1.0);
    } else {
        qc = ad.ps * (166.92158 * dm::pow(mach, 7.0) / dm::pow(7.0 * mach * mach - 1.0, 2.5) - 1.0);
    }
    const double a0 = std::sqrt(kGammaAir * kRAir * kSeaLevelTemperature);
    d.cas = a0 * std::sqrt(5.0 * (dm::pow(qc / kSeaLevelPressure + 1.0, 2.0 / 7.0) - 1.0));
    const Vec3 v_ned{sim::dot(s_.velocity, f.north), sim::dot(s_.velocity, f.east),
                     sim::dot(s_.velocity, f.down)};
    d.vertical_speed = -v_ned.z;
    d.ground_speed = std::sqrt(v_ned.x * v_ned.x + v_ned.y * v_ned.y);
    d.nz = -specific_force_.z / kG0;
    d.ny = specific_force_.y / kG0;
    const Vec3 w_rel = s_.omega - to_body(s_.attitude, kEarthOmega);
    d.rates_dps = w_rel * kDeg;
    d.thrust = engine_.thrust(ad.mach, ad.altitude);
    d.fuel = fuel_;
    const Mass m = mass();
    d.mass = m.m;
    d.xcg = m.xcg;
    d.weight_on_wheels = on_ground_;
    return d;
}

bool F16::place_in_air(double lat, double lon, double altitude, double heading, double tas,
                       const Atmosphere& atm, double fuel_fraction, double gamma) {
    fuel_ = std::clamp(fuel_fraction, 0.0, 1.0) * fuel_max_;
    gear_pos_ = 0.0;
    sb_pos_ = 0.0;
    on_ground_ = false;
    time_ = 0.0;
    const Mass m = mass();
    const Air air = isa(altitude, atm.delta_temperature);
    const double qbar = 0.5 * air.density * tas * tas;
    const double mach = tas / air.sound_speed;
    const F16Geometry& g = aero_.geometry();
    const double qs = qbar * g.wing_area;
    const Vec3 p0 = geo::to_ecef({sim::radians(lat), sim::radians(lon), sim::metres(altitude)});
    const double grav = sim::norm(geo::gravity_ecef(p0));

    auto coeffs = [&](double alpha, double dh) {
        AeroInput in;
        in.alpha_deg = alpha;
        in.airspeed = tas;
        in.mach = mach;
        in.qbar = qbar;
        in.dh_deg = dh;
        in.dlef_deg = flcs_.lef_steady(alpha, qbar, air.pressure);
        in.dtef_deg = flcs_.tef_command(qbar, air.pressure, false);
        in.xcg = m.xcg;
        return aero_.evaluate(in);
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
        return qs * coeffs(alpha, dh).cz + m.m * grav * dm::cos((alpha + gamma * kDeg) * kRad);
    };
    double lo = -5.0, hi = 25.0;
    const double r_lo = z_residual(lo), r_hi = z_residual(hi);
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
    const double thrust = m.m * grav * dm::sin(theta) - qs * coeffs(alpha, dh).cx;

    // Engine power for that thrust, then the throttle for that power.
    double plo = 0.0, phi = 100.0;
    engine_.reset(0.0);
    if (engine_.thrust(mach, altitude) > thrust) {
        trim_throttle_ = 0.0;
    } else {
        engine_.reset(1.0);
        if (engine_.thrust(mach, altitude) < thrust) {
            return false;
        }
        for (int i = 0; i < 60; ++i) {
            const double mid = 0.5 * (plo + phi);
            const double t = mid <= 50.0
                                 ? mid / 50.0 * F16Engine::kMilitaryThrottle
                                 : F16Engine::kMilitaryThrottle +
                                       (mid - 50.0) / 50.0 * (1.0 - F16Engine::kMilitaryThrottle);
            engine_.reset(t);
            (engine_.thrust(mach, altitude) < thrust ? plo : phi) = mid;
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
    specific_force_ = Vec3{qs * ac.cx + engine_.thrust(mach, altitude), 0.0, qs * ac.cz} / m.m;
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
    fuel_ = std::clamp(fuel_fraction, 0.0, 1.0) * fuel_max_;
    gear_pos_ = 1.0;
    sb_pos_ = 0.0;
    time_ = 0.0;
    // Start with the wheels just touching, then let the struts settle.
    Vec3 up;
    const Vec3 surface = geo::to_ecef({sim::radians(lat), sim::radians(lon), sim::metres(0.0)});
    const double h0 = terrain.height_above(surface, up);
    const double elevation = -h0;
    s_.position = geo::to_ecef(
        {sim::radians(lat), sim::radians(lon), sim::metres(elevation + wheels_[0].z - 0.05)});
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

// --- state snapshots -----------------------------------------------------------

template <typename Self, typename V>
void F16::visit_state(Self& self, V&& v) {
    const auto vec = [&](auto& x) {
        v(x.x);
        v(x.y);
        v(x.z);
    };
    vec(self.s_.position);
    vec(self.s_.velocity);
    v(self.s_.attitude.w);
    v(self.s_.attitude.x);
    v(self.s_.attitude.y);
    v(self.s_.attitude.z);
    vec(self.s_.omega);
    v(self.fuel_);
    v(self.gear_pos_);
    v(self.sb_pos_);
    v(self.trim_throttle_);
    v(self.time_);
    vec(self.specific_force_);
    v(self.on_ground_);
    F16Engine::visit_state(self.engine_, v);
    F16Flcs::visit_state(self.flcs_, v);
}

std::size_t F16::state_size() const {
    std::size_t n = 0;
    visit_state(*this, [&n](const auto&) { ++n; });
    return n;
}

std::size_t F16::save_state(std::span<double> out) const {
    const std::size_t n = state_size();
    if (out.size() < n) {
        return 0;
    }
    std::size_t i = 0;
    visit_state(*this, [&](const auto& x) {
        if constexpr (std::is_same_v<std::remove_cvref_t<decltype(x)>, bool>) {
            out[i++] = x ? 1.0 : 0.0;
        } else {
            out[i++] = x;
        }
    });
    return n;
}

bool F16::load_state(std::span<const double> in) {
    if (in.size() != state_size()) {
        return false;
    }
    std::size_t i = 0;
    visit_state(*this, [&](auto& x) {
        if constexpr (std::is_same_v<std::remove_cvref_t<decltype(x)>, bool>) {
            x = in[i++] != 0.0;
        } else {
            x = in[i++];
        }
    });
    return true;
}

}  // namespace viper::fm
