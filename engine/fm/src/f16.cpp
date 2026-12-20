#include "f16_internal.hpp"

#include <viper/fm/f16_gear.hpp>
#include <viper/fm/f16_mass.hpp>

#include <algorithm>
#include <cmath>
#include <limits>
#include <type_traits>
#include <utility>

namespace viper::fm {

using namespace detail;  // frame helpers, air data (f16_internal.hpp)

namespace {

// Speed-brake actuation rate (assumption: about 1.5 s to full travel).
constexpr double kSpeedBrakeRate = 40.0;

}  // namespace

Quat attitude_from_euler(double lat, double lon, double heading, double pitch, double roll) {
    const geo::NedFrame f = geo::ned_frame(sim::radians(lat), sim::radians(lon));
    const Quat ned_to_ecef_q = from_columns(f.north, f.east, f.down);
    const Quat body_to_ned =
        axis_angle({0, 0, 1}, heading) * axis_angle({0, 1, 0}, pitch) * axis_angle({1, 0, 0}, roll);
    return sim::normalized(ned_to_ecef_q * body_to_ned);
}

F16::F16(const std::filesystem::path& data_fm) : F16(F16Data::load(data_fm)) {}

F16::F16(std::shared_ptr<const F16Data> data)
    : data_(std::move(data)), flcs_(data_->flcs, kStep), engine_(data_->engine) {
    fuel_ = data_->mass.fuel_max;
}

MassProperties F16::mass() const noexcept {
    return mass_properties(data_->mass, data_->aero->geometry(), fuel_, data_->stores, stores_);
}

F16::Forces F16::forces(const BodyState& s, const MassProperties& m, const Controls& c,
                        const Terrain& terrain, const Atmosphere& atm, double steer_deg) const {
    Forces out;
    const AirData ad = air_data(s, atm);
    const F16Geometry& g = data_->aero->geometry();
    const Surfaces& sf = flcs_.surfaces();
    const Vec3 w_rel = s.omega - to_body(s.attitude, kEarthOmega);

    // Aerodynamics (TP-1538 build-up)
    AeroInput in;
    in.alpha_deg = ad.alpha * kDeg;
    in.beta_deg = ad.beta * kDeg;
    in.airspeed = ad.tas;
    in.mach = ad.mach;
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
    const AeroCoefficients ac = data_->aero->evaluate(in);
    const double qs = ad.qbar * g.wing_area;
    out.force = {qs * ac.cx, qs * ac.cy, qs * ac.cz};
    out.moment = {qs * g.span * ac.cl, qs * g.mac * ac.cm, qs * g.span * ac.cn};

    // Thrust along the body x axis through the CG (as in TP-1538)
    out.force.x += engine_.thrust(ad.mach, ad.altitude, ad.air);

    // Landing gear: the wheels in contact, added in wheel order
    if (gear_pos_ >= 1.0) {
        GearInput gi;
        gi.position = s.position;
        gi.velocity = s.velocity;
        gi.attitude = s.attitude;
        gi.w_rel = w_rel;
        gi.cg_aft = m.cg_aft;
        gi.steer_deg = steer_deg;
        gi.brake_left = c.brake_left;
        gi.brake_right = c.brake_right;
        for (const WheelForce& w : gear_forces(data_->gear, gi, terrain)) {
            if (w.contact) {
                out.on_ground = true;
                out.force += w.force;
                out.moment += w.moment;
            }
        }
    }
    // External stores: drag along the airflow, at the butt line of each
    // store (an uneven load yaws the jet). Estimated by method, DR-53.
    if (const StoreDrag sd = store_drag(data_->stores, stores_, ad.mach);
        sd.area > 0.0 && ad.tas > 1.0) {
        const double k = -ad.qbar / ad.tas;
        const Vec3 drag = ad.v_body * (k * sd.area);
        const Vec3 drag_right = ad.v_body * (k * sd.area_right);
        out.force += drag;
        out.moment.x += drag_right.z;
        out.moment.z -= drag_right.x;
    }
    // An uneven load puts the CG beside the plane of symmetry, where the
    // forces above act: their moment about the CG.
    if (m.cg_right != 0.0) {
        out.moment.x -= m.cg_right * out.force.z;
        out.moment.z += m.cg_right * out.force.x;
    }
    return out;
}

void F16::set_loadout(const std::array<Store, kStations>& stores, double external_fuel_fraction) {
    const double f = std::clamp(external_fuel_fraction, 0.0, 1.0);
    for (std::size_t i = 0; i < kStations; ++i) {
        stores_.store[i] = stores[i];
        stores_.fuel[i] = f * data_->stores[stores[i]].fuel_capacity;
    }
}

void F16::release(std::size_t station) noexcept {
    if (station < kStations) {
        stores_.store[station] = Store::kNone;
        stores_.fuel[station] = 0.0;
    }
}

F16::StationState F16::station_state(std::size_t station) const noexcept {
    if (station >= kStations) {
        return {};
    }
    const MassProperties m = mass();
    const F16StoresData::Position& p = data_->stores.station[station];
    // From the state point, which fm keeps at the reference height as
    // everywhere else: the reference point is cg_aft ahead of the CG and
    // cg_right to its left (the aero moments in this file use the cg_right
    // arm, the gear only the x shift). The CG height is not modelled: the
    // station's z is kept whole, but the state point is not moved to the
    // CG's z (0 cm for tip stores, about 1 cm for four missiles, up to
    // about 8 cm with two full wing tanks, and |w| x cz in the velocity).
    const Vec3 r{p.x + m.cg_aft, p.y - m.cg_right, p.z};
    const Vec3 w_rel = s_.omega - to_body(s_.attitude, kEarthOmega);
    return {s_.position + to_ecef(s_.attitude, r),
            s_.velocity + to_ecef(s_.attitude, sim::cross(w_rel, r))};
}

F16::Deriv F16::derivative(const BodyState& s, const MassProperties& m, const Controls& c,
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
    if (failed_) {
        return;
    }
    // The parts run in this fixed order, each from the outputs of the ones
    // before it; the order is part of the deterministic result.
    //
    // 1. Sensors and flight controls, 2. engine, 3. gear and speed-brake
    // actuators: sampled once per step and held over it, like a digital system.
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
    gear_pos_ =
        std::clamp(gear_pos_ + std::clamp(gear_target - gear_pos_, -kStep / data_->gear.transit,
                                          kStep / data_->gear.transit),
                   0.0, 1.0);
    const double sb_target = c.speed_brake ? 60.0 : 0.0;
    sb_pos_ = std::clamp(sb_pos_ + std::clamp(sb_target - sb_pos_, -kSpeedBrakeRate * kStep,
                                              kSpeedBrakeRate * kStep),
                         0.0, 60.0);
    const double steer = (c.nosewheel_steering && on_ground_)
                             ? std::clamp(c.yaw, -1.0, 1.0) * data_->gear.nws_max
                             : 0.0;

    // 4. Mass, then 5. the rigid body: RK4 over the forces of the aero,
    // propulsion and gear parts (forces()).
    const MassProperties m = mass();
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
    const auto finite = [](const Vec3& v) {
        return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
    };
    if (!finite(n.position) || !finite(n.velocity) || !finite(n.omega) ||
        !std::isfinite(n.attitude.w) || !std::isfinite(n.attitude.x) ||
        !std::isfinite(n.attitude.y) || !std::isfinite(n.attitude.z)) {
        failed_ = true;  // keep the last good state
        return;
    }
    s_ = n;

    // 6. Fuel burn (moves the CG: mass() reads fuel_), then 7. the outputs
    // the sensors read on the next step.
    const AirData ad = air_data(s_, atm);
    // External tanks first, then the internal fuel.
    const double burned = engine_.fuel_flow(ad.mach, ad.altitude, ad.air) * kStep;
    fuel_ = std::max(0.0, fuel_ - burn_external(stores_, burned));
    if (fuel_ <= 0.0) {
        engine_.reset(0.0);  // flame-out: no thrust model for windmilling yet
    }

    const MassProperties m2 = mass();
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
    d.thrust = engine_.thrust(ad.mach, ad.altitude, ad.air);
    d.fuel = fuel_;
    d.fuel_external = stores_.fuel_total();
    const MassProperties m = mass();
    d.mass = m.m;
    d.xcg = m.xcg;
    d.weight_on_wheels = on_ground_;
    return d;
}

}  // namespace viper::fm
