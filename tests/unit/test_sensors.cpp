// The sensors library (game/sensors): geometry, infrared, radar and laser
// functions, against hand-calculated numbers.
#include "test_harness.hpp"

#include <viper/core/dmath.hpp>
#include <viper/fm/atmosphere.hpp>
#include <viper/sensors/geometry.hpp>
#include <viper/sensors/infrared.hpp>
#include <viper/sensors/laser.hpp>
#include <viper/sensors/radar.hpp>
#include <viper/session/session.hpp>
#include <viper/sim/geo.hpp>
#include <viper/sim/ground.hpp>
#include <viper/sim/sun.hpp>
#include <viper/sim/world.hpp>
#include <viper/world/components.hpp>
#include <viper/world/environment.hpp>

#include <cmath>
#include <filesystem>

using namespace viper;
namespace geo = sim::geo;
namespace sn = viper::sensors;

namespace {

bool near(double a, double b, double tol = 1e-9) {
    return std::abs(a - b) <= tol;
}
bool rel_near(double a, double b, double rel) {
    return std::abs(a - b) <= rel * std::abs(b);
}

constexpr double kLat = 36.0;
constexpr double kLon = -115.0;

// A point `north`, `east` m from the base point and `up` m above it, on the
// flat ground at height 0.
sim::Vec3 at(double north, double east, double up) {
    const geo::Geodetic base{sim::degrees(kLat), sim::degrees(kLon), sim::metres(0.0)};
    const geo::NedFrame f = geo::ned_frame(base.latitude, base.longitude);
    return geo::to_ecef(base) + f.north * north + f.east * east - f.down * up;
}

// A point `north` m along the meridian from the base point and `up` m above the
// ground there, following the curve of the Earth (`at` follows the tangent
// plane, which lifts far points above the surface).
sim::Vec3 curved(double north, double up) {
    constexpr double kEarthRadius = 6.371e6;
    const geo::Geodetic g{sim::degrees(kLat + north / kEarthRadius * 180.0 / 3.14159265358979),
                          sim::degrees(kLon), sim::metres(up)};
    return geo::to_ecef(g);
}

sim::Vec3 north_dir() {
    const geo::NedFrame f = geo::ned_frame(sim::degrees(kLat), sim::degrees(kLon));
    return f.north;
}
sim::Vec3 east_dir() {
    const geo::NedFrame f = geo::ned_frame(sim::degrees(kLat), sim::degrees(kLon));
    return f.east;
}

// Attitude with the body x axis along unit vector d (not exactly opposite x).
sim::Quat facing(const sim::Vec3& d) {
    const sim::Vec3 x{1.0, 0.0, 0.0};
    const sim::Vec3 c = sim::cross(x, d);
    return sim::normalized(sim::Quat{1.0 + sim::dot(x, d), c.x, c.y, c.z});
}

world::Kinematics kin(const sim::Vec3& pos, const sim::Vec3& vel = {},
                      const sim::Quat& att = sim::Quat{}) {
    world::Kinematics k;
    k.ecef = pos;
    k.velocity = vel;
    k.attitude = att;
    return k;
}

world::Environment flat_env() {
    world::Environment env;
    env.set_flat_elevation(0.0);
    return env;
}

sn::IrParams ir_params() {
    sn::IrParams p;
    p.sensitivity = 1e-6;
    p.atmosphere_loss = 0.2;
    p.ground_clutter = {1.0, 1.0, 3.0, 2.0, 4.0, 2.0, 1.5};
    p.sun_strength = 50.0;
    p.sun_half_angle = 0.1;
    return p;
}

world::Signature jet_sig(double heat) {
    world::Signature s;
    s.heat = heat;
    s.heat_aspect = {0.5, 1.0, 2.0};
    return s;
}

// Longest range (to 30 km, 100 m steps) at which the signal still meets the
// sensitivity: sensor at the base point, source `range` m north of it,
// both `alt` m up. The source's nose points along `nose`.
double lock_range(const world::Environment& env, double alt, const world::Signature& sig,
                  const sim::Vec3& nose) {
    const sn::IrParams p = ir_params();
    const auto sensor = kin(at(0.0, 0.0, alt));
    double best = 0.0;
    for (int step = 1; step <= 300; ++step) {
        const double r = 100.0 * step;
        const auto source = kin(at(r, 0.0, alt), {}, facing(nose));
        if (sn::ir_signal(env, p, sensor, source, sig) >= p.sensitivity) {
            best = r;
        }
    }
    return best;
}

std::filesystem::path data_dir() {
    return std::filesystem::path(VIPER_DATA_DIR);
}

}  // namespace

VIPER_TEST("sensors: look gives range, closing speed, off-boresight angle and line-of-sight rate") {
    const sim::Vec3 p0 = at(0.0, 0.0, 1000.0);
    const auto sensor = kin(p0);
    const auto source = kin(p0 + sim::Vec3{3000.0, 4000.0, 0.0}, {0.0, -100.0, 0.0});
    const sn::Look l = sn::look(sensor, {2.0, 0.0, 0.0}, source);  // axis need not be unit
    CHECK(near(l.range, 5000.0, 1e-9));
    CHECK(near(l.direction.x, 0.6) && near(l.direction.y, 0.8) && near(l.direction.z, 0.0));
    CHECK(near(l.closing, 80.0, 1e-9));
    CHECK(near(l.off_boresight, core::dm::acos(0.6), 1e-12));
    CHECK(near(l.los_rate.x, 0.0096, 1e-12) && near(l.los_rate.y, -0.0072, 1e-12));
    CHECK(near(sim::dot(l.los_rate, l.direction), 0.0, 1e-15));
    // A receding source has negative closing speed.
    const auto away = kin(p0 + sim::Vec3{1000.0, 0.0, 0.0}, {50.0, 0.0, 0.0});
    CHECK(near(sn::look(sensor, {1.0, 0.0, 0.0}, away).closing, -50.0));
    // Zero range: the direction falls back to the axis, no NaN.
    const sn::Look z = sn::look(sensor, {0.0, 1.0, 0.0}, sensor);
    CHECK(z.range == 0.0 && near(z.direction.y, 1.0));
}

VIPER_TEST("sensors: ground behind a source looking down, none looking up") {
    const world::Environment env = flat_env();
    const auto high = kin(at(0.0, 0.0, 3000.0));
    const auto low = kin(at(5000.0, 0.0, 500.0));
    const sn::Look down = sn::look(high, north_dir(), low);
    CHECK(sn::ground_behind(env, high.ecef, down, 5000.0));
    // A source already below the ground: there is no clear start, so the hit
    // collapses onto the source itself.
    const auto buried = kin(at(5000.0, 0.0, -100.0));
    const sn::Look into = sn::look(high, north_dir(), buried);
    sim::Vec3 under_hit;
    CHECK(sn::ground_hit(env, high.ecef, into, 5000.0, under_hit));
    CHECK(sim::norm(under_hit - buried.ecef) < 1e-3);
    // Too short a ray does not reach the ground.
    CHECK(!sn::ground_behind(env, high.ecef, down, 100.0));
    sim::Vec3 hit;
    CHECK(sn::ground_hit(env, high.ecef, down, 5000.0, hit));
    CHECK(near(env.height_above_ground(hit), 0.0, 0.5));

    const sn::Look up = sn::look(low, north_dir(), kin(at(0.0, 0.0, 3000.0)));
    CHECK(!sn::ground_behind(env, low.ecef, up, 5000.0));
}

VIPER_TEST("sensors: radial ground speed is the velocity along the look direction") {
    const auto src = kin(at(0.0, 0.0, 100.0), north_dir() * 120.0 + east_dir() * 50.0);
    CHECK(near(sn::radial_ground_speed(src, north_dir()), 120.0, 1e-9));
    CHECK(near(sn::radial_ground_speed(src, east_dir()), 50.0, 1e-9));
}

VIPER_TEST("sensors: infrared signal is heat over range squared with atmosphere loss") {
    const world::Environment env = flat_env();
    sn::IrParams p = ir_params();
    p.atmosphere_loss = 0.0;
    world::Signature sig = jet_sig(100.0);
    sig.skin_heat = 20.0;
    const auto sensor = kin(at(0.0, 0.0, 10.0));
    // Beam on: heat x 1 + skin = 120, at 1000 m: 120 / 1e6.
    const auto beam = kin(at(1000.0, 0.0, 10.0), {}, facing(east_dir()));
    CHECK(rel_near(sn::ir_signal(env, p, sensor, beam, sig), 1.2e-4, 1e-9));
    // With loss 0.1 per km: the path is the 1 km range scaled by the mean air
    // density at both ends over the sea-level density (a little under 1 km at 10 m).
    p.atmosphere_loss = 0.1;
    const double mean_density = 0.5 * (env.air(sensor.ecef).density + env.air(beam.ecef).density);
    const double path_km = 1.0 * mean_density / fm::isa(0.0).density;
    CHECK(path_km < 1.0 && path_km > 0.99);
    // std::exp is a deliberate independent oracle for the library's core::dm::exp.
    CHECK(rel_near(sn::ir_signal(env, p, sensor, beam, sig), 1.2e-4 * std::exp(-0.1 * path_km),
                   1e-6));
    // Tail aspect (nose away from the sensor) uses the tail multiplier of 2.
    p.atmosphere_loss = 0.0;
    const auto tail = kin(at(1000.0, 0.0, 10.0), {}, facing(north_dir()));
    CHECK(rel_near(sn::ir_signal(env, p, sensor, tail, sig), (200.0 + 20.0) / 1e6, 1e-9));
    // Cold source gives nothing.
    CHECK(sn::ir_signal(env, p, sensor, tail, jet_sig(0.0)) == 0.0);
    // Hidden by the curve of the Earth: 100 km apart at 10 m.
    const auto far = kin(curved(100000.0, 10.0), {}, facing(north_dir()));
    CHECK(sn::ir_signal(env, p, sensor, far, sig) == 0.0);
    // Zero distance gives 0, not a NaN or a zero direction into the aspect weights.
    CHECK(sn::ir_signal(env, p, sensor, kin(sensor.ecef), sig) == 0.0);
    // Under 1 m the direction still uses the real distance: the aspect is the
    // tail one (x2), and only the 1/r^2 term is floored at 1 m.
    const auto close = kin(at(0.5, 0.0, 10.0), {}, facing(north_dir()));
    CHECK(rel_near(sn::ir_signal(env, p, sensor, close, sig), (200.0 + 20.0) / 1.0, 1e-9));
}

VIPER_TEST(
    "sensors: infrared lock range falls with throttle, rises with tail aspect and altitude") {
    const world::Environment env = flat_env();
    const sim::Vec3 away = north_dir();
    const sim::Vec3 toward = -north_dir();
    // Hand calculation. At sea-level-ish density the path is r km x (mean
    // density / 1.225) ~ 0.99 r km at 10 m, so signal = E x exp(-0.2 x 0.99 x r_km) / r^2
    // against the sensitivity 1e-6, stepping 100 m.
    // Full throttle, tail: E = 100 x 2 = 200. At 7000 m: 200 x e^(-1.386) / 4.9e7
    // = 1.008e-6 >= 1e-6; at 7100 m: 0.960e-6 < 1e-6. Lock range 7000 m.
    const double full = lock_range(env, 10.0, jet_sig(100.0), away);
    // Idle: E = 10 x 2 = 20. At 3200 m: 20 x e^(-0.633) / 1.024e7 = 1.031e-6;
    // at 3300 m: 0.950e-6. Lock range 3200 m.
    const double idle = lock_range(env, 10.0, jet_sig(10.0), away);
    // Nose on: E = 100 x 0.5 = 50. At 4500 m: 50 x e^(-0.891) / 2.025e7 = 1.005e-6;
    // at 4600 m: 0.943e-6. Lock range 4500 m.
    const double nose = lock_range(env, 10.0, jet_sig(100.0), toward);
    // Full throttle at 10 km: mean air density between the two ends is about
    // 0.41 kg/m^3 (x0.34 of sea level), so the loss is much smaller. At 10000 m:
    // 200 x e^(-0.2 x 0.337 x 10) / 1e8 = 1.020e-6; at 10100 m: 0.993e-6. Lock range 10000 m.
    const double high = lock_range(env, 10000.0, jet_sig(100.0), away);
    CHECK(near(full, 7000.0, 0.0));
    CHECK(near(idle, 3200.0, 0.0));
    CHECK(near(nose, 4500.0, 0.0));
    CHECK(near(high, 10000.0, 0.0));
    // The properties behind the numbers.
    CHECK(full > 1000.0);
    CHECK(idle > 0.0 && idle < full);
    CHECK(nose > 0.0 && nose < full);
    CHECK(high > full);
}

VIPER_TEST("sensors: looking down at ground needs a stronger signal than looking up") {
    const world::Environment env = flat_env();
    const sn::IrParams p = ir_params();
    const auto high = kin(at(0.0, 0.0, 3000.0));
    const auto low = kin(at(5000.0, 0.0, 500.0));
    const sn::Look down = sn::look(high, north_dir(), low);
    CHECK(near(sn::ir_threshold(env, p, high.ecef, down), 3e-6, 1e-18));  // Bare = 3
    const sn::Look up = sn::look(low, north_dir(), kin(at(0.0, 0.0, 3000.0)));
    CHECK(near(sn::ir_threshold(env, p, low.ecef, up), 1e-6, 1e-18));
}

VIPER_TEST("sensors: the sun gives a signal inside the half angle and none outside") {
    sim::World w{7};
    session::Session s{w, data_dir(), nullptr};
    flight::Spawn spawn;
    spawn.epoch_days = sim::days_since_j2000(2026, 6, 21, 20.0);
    s.flight.populate(w, spawn);
    w.run_until(400);
    const sn::IrParams p = ir_params();
    const sim::Vec3 sun = s.environment.sun_direction(w);
    const sim::Vec3 perp = sim::normalized(sim::cross(sun, {0.0, 0.0, 1.0}));
    const auto tilted = [&](double angle) {
        return sun * core::dm::cos(angle) + perp * core::dm::sin(angle);
    };
    CHECK(sn::ir_sun(s.environment, w, p, sun) == 50.0);
    CHECK(sn::ir_sun(s.environment, w, p, tilted(0.09)) == 50.0);
    CHECK(sn::ir_sun(s.environment, w, p, tilted(0.11)) == 0.0);
    CHECK(sn::ir_sun(s.environment, w, p, -sun) == 0.0);
    // A zero axis has no direction: no signal.
    CHECK(sn::ir_sun(s.environment, w, p, sim::Vec3{}) == 0.0);
}

VIPER_TEST("sensors: radar range scales with the fourth root of cross-section") {
    sn::RadarParams p;
    p.reference_range = 50000.0;
    p.reference_rcs = 5.0;
    CHECK(near(sn::radar_range(p, 5.0), 50000.0, 1e-6));
    CHECK(near(sn::radar_range(p, 80.0), 100000.0, 1e-6));  // sixteen-fold doubles it
    CHECK(sn::radar_range(p, 0.0) == 0.0);
    CHECK(sn::radar_range(p, -1.0) == 0.0);
}

VIPER_TEST("sensors: semi-active seen within the two-leg budget, never without line of sight") {
    const world::Environment env = flat_env();
    sn::RadarParams p;
    p.reference_range = 50000.0;
    p.reference_rcs = 5.0;
    const sim::Vec3 base = at(0.0, 0.0, 3000.0);
    // Either side of the boundary: both legs 50 km at power 1 is radar_range.
    CHECK(sn::bistatic_seen(env, p, base, 1.0, 5.0, at(49990.0, 0.0, 3000.0), base));
    CHECK(!sn::bistatic_seen(env, p, base, 1.0, 5.0, at(50010.0, 0.0, 3000.0), base));
    // Both legs 49 km: inside the budget at power 1; 51 km: outside.
    CHECK(sn::bistatic_seen(env, p, base, 1.0, 5.0, at(49000.0, 0.0, 3000.0), base));
    CHECK(!sn::bistatic_seen(env, p, base, 1.0, 5.0, at(51000.0, 0.0, 3000.0), base));
    // More power or more cross-section buys range.
    CHECK(sn::bistatic_seen(env, p, base, 16.0, 5.0, at(51000.0, 0.0, 3000.0), base));
    CHECK(sn::bistatic_seen(env, p, base, 1.0, 80.0, at(51000.0, 0.0, 3000.0), base));
    // Unequal legs: product matters (25 km x 75 km is as good as 43.3 x 43.3).
    CHECK(sn::bistatic_seen(env, p, base, 1.0, 5.0, at(25000.0, 0.0, 3000.0),
                            at(100000.0, 0.0, 3000.0)));
    // Plenty of power, but one leg has no line of sight (target in the ground, or
    // the receiver below the curve).
    CHECK(!sn::bistatic_seen(env, p, base, 1e12, 5.0, at(1000.0, 0.0, -50.0), base));
    CHECK(
        !sn::bistatic_seen(env, p, base, 1e12, 5.0, at(1000.0, 0.0, 10.0), curved(100000.0, 10.0)));
    CHECK(
        !sn::bistatic_seen(env, p, curved(100000.0, 10.0), 1e12, 5.0, at(1000.0, 0.0, 10.0), base));
    // The same geometry with the far end raised clear of the curve is seen.
    CHECK(sn::bistatic_seen(env, p, base, 1e12, 5.0, at(1000.0, 0.0, 10.0),
                            curved(100000.0, 3000.0)));
}

VIPER_TEST("sensors: a crossing source over ground is in the notch, against sky it is not") {
    const world::Environment env = flat_env();
    sn::RadarParams p;
    p.notch_speed = 30.0;
    const sim::Vec3 east_fast = east_dir() * 200.0;

    // Looking down: the sensor high, the source crossing at 90 degrees.
    const auto high = kin(at(0.0, 0.0, 3000.0));
    const auto crossing = kin(at(4000.0, 0.0, 500.0), east_fast);
    const sn::Look down = sn::look(high, north_dir(), crossing);
    CHECK(sn::in_notch(env, p, high, crossing, down));
    // The same source closing at speed is outside the notch.
    const auto closing = kin(at(4000.0, 0.0, 500.0), -down.direction * 200.0);
    CHECK(!sn::in_notch(env, p, high, closing, sn::look(high, north_dir(), closing)));

    // Seen from below against sky: no ground behind, so not in the notch...
    const auto low = kin(at(0.0, 0.0, 500.0));
    const auto above = kin(at(4000.0, 0.0, 3000.0), east_fast);
    const sn::Look up = sn::look(low, north_dir(), above);
    CHECK(!sn::in_notch(env, p, low, above, up));
    // ...unless the filter works without clutter.
    p.filter_without_clutter = true;
    CHECK(sn::in_notch(env, p, low, above, up));

    // Exactly at |v| == notch_speed is outside (the test is >=). Moving along
    // the look direction at 30 m/s, and just under it.
    const auto at_limit = kin(at(4000.0, 0.0, 500.0), down.direction * 30.0);
    CHECK(!sn::in_notch(env, p, high, at_limit, sn::look(high, north_dir(), at_limit)));
    const auto under = kin(at(4000.0, 0.0, 500.0), down.direction * 29.999);
    CHECK(sn::in_notch(env, p, high, under, sn::look(high, north_dir(), under)));
}

VIPER_TEST("sensors: multipath error grows linearly as a low target nears smooth ground") {
    const world::Environment env = flat_env();
    sn::RadarParams p;
    p.multipath_height = 100.0;
    CHECK(near(sn::multipath_error(env, p, kin(at(0.0, 0.0, 0.0))), 1.0, 1e-6));
    CHECK(near(sn::multipath_error(env, p, kin(at(0.0, 0.0, 100.0))), 0.0, 1e-6));
    CHECK(near(sn::multipath_error(env, p, kin(at(0.0, 0.0, 25.0))), 0.75, 1e-9));
    CHECK(near(sn::multipath_error(env, p, kin(at(0.0, 0.0, 50.0))), 0.5, 1e-9));
    CHECK(sn::multipath_error(env, p, kin(at(0.0, 0.0, 200.0))) == 0.0);
    p.multipath_height = 0.0;
    CHECK(sn::multipath_error(env, p, kin(at(0.0, 0.0, 25.0))) == 0.0);
}

VIPER_TEST("sensors: emitter signal is strong in the beam, weak outside, zero when off") {
    world::Emitter e;
    e.kind = world::emitter::kTrackRadar;
    e.on = 1;
    e.power = 100.0;
    e.beam_half_angle = 0.1;
    const auto owner = kin(at(0.0, 0.0, 1000.0), {}, facing(north_dir()));
    // Boresight is body x, which points north.
    const double in_beam = sn::emitter_signal(e, owner, at(1000.0, 0.0, 1000.0));
    CHECK(rel_near(in_beam, 100.0 / 1e6, 1e-9));
    const double off_beam = sn::emitter_signal(e, owner, at(0.0, 1000.0, 1000.0));
    CHECK(rel_near(off_beam, in_beam * sn::kSidelobeGain, 1e-9));
    e.on = 0;
    CHECK(sn::emitter_signal(e, owner, at(1000.0, 0.0, 1000.0)) == 0.0);
    // Kind none: nothing, even switched on.
    e.on = 1;
    e.kind = world::emitter::kNone;
    CHECK(sn::emitter_signal(e, owner, at(1000.0, 0.0, 1000.0)) == 0.0);
    // A zero boresight has no beam: nothing.
    e.kind = world::emitter::kTrackRadar;
    e.boresight_body = sim::Vec3{};
    CHECK(sn::emitter_signal(e, owner, at(1000.0, 0.0, 1000.0)) == 0.0);
}

namespace {
// Flat ground that reports a chosen surface kind.
struct KindGround final : sim::Ground {
    sim::FlatGround flat{0.0};
    sim::SurfaceKind kind;
    explicit KindGround(sim::SurfaceKind k) : kind(k) {}
    double height_above(const sim::Vec3& e, sim::Vec3& up) const override {
        return flat.height_above(e, up);
    }
    bool line_of_sight(const sim::Vec3& a, const sim::Vec3& b) const override {
        return flat.line_of_sight(a, b);
    }
    sim::SurfaceKind surface_kind(const sim::Vec3&) const override { return kind; }
};
}  // namespace

VIPER_TEST("sensors: surface kind decides multipath error and infrared ground clutter") {
    using K = sim::SurfaceKind;
    const sn::IrParams ip = ir_params();
    sn::RadarParams rp;
    rp.multipath_height = 100.0;
    const auto high = kin(at(0.0, 0.0, 3000.0));
    const auto low = kin(at(5000.0, 0.0, 500.0));
    const sn::Look down = sn::look(high, north_dir(), low);
    for (const K k : {K::Unknown, K::Water, K::Bare, K::Vegetation, K::Urban, K::Paved, K::Snow}) {
        const KindGround g(k);
        world::Environment env;
        env.set_ground(&g);
        const bool multipath = k == K::Water || k == K::Paved || k == K::Bare;
        CHECK(near(sn::multipath_error(env, rp, kin(at(0.0, 0.0, 25.0))), multipath ? 0.75 : 0.0,
                   1e-9));
        const double expect = ip.sensitivity * ip.ground_clutter[static_cast<std::size_t>(k)];
        CHECK(near(sn::ir_threshold(env, ip, high.ecef, down), expect, 1e-18));
    }
}

VIPER_TEST("sensors: laser spot is seen only with line of sight on both legs, in range and view") {
    const world::Environment env = flat_env();
    const sim::Vec3 designator = at(0.0, 0.0, 3000.0);
    const sim::Vec3 spot = at(8000.0, 0.0, 1.0);
    const sim::Vec3 seeker = at(0.0, 2000.0, 3000.0);
    const sim::Vec3 axis = spot - seeker;
    CHECK(sn::laser_spot_visible(env, designator, spot, seeker, 20000.0, 0.5, axis) == 1.0);
    CHECK(sn::laser_spot_visible(env, designator, spot, seeker, 5000.0, 0.5, axis) == 0.0);
    CHECK(sn::laser_spot_visible(env, designator, spot, seeker, 20000.0, 0.5, -axis) == 0.0);
    // A spot exactly on the ground (height 0) is still seen.
    const sim::Vec3 ground_spot = curved(8000.0, 0.0);
    CHECK(sn::laser_spot_visible(env, designator, ground_spot, seeker, 20000.0, 0.5,
                                 ground_spot - seeker) == 1.0);
    // A spot below the ground is not.
    const sim::Vec3 buried = curved(8000.0, -20.0);
    CHECK(sn::laser_spot_visible(env, designator, buried, seeker, 20000.0, 0.5, buried - seeker) ==
          0.0);
    // The designator below the ground: no line of sight on its leg.
    CHECK(sn::laser_spot_visible(env, at(0.0, 0.0, -10.0), spot, seeker, 20000.0, 0.5, axis) ==
          0.0);
    // The seeker beyond the curve of the Earth.
    const sim::Vec3 far = curved(100000.0, 10.0);  // 1 m spot is below its horizon
    CHECK(sn::laser_spot_visible(env, designator, spot, far, 1e7, 3.0, spot - far) == 0.0);
    // Field of view: the spot's angle off the seeker's axis, either side of the half angle.
    const sim::Vec3 to_spot = sim::normalized(spot - seeker);
    const sim::Vec3 side = sim::normalized(sim::cross(to_spot, sim::normalized(seeker)));
    const double fov = 0.5;
    const auto tilted_axis = [&](double angle) {
        return to_spot * core::dm::cos(angle) + side * core::dm::sin(angle);
    };
    CHECK(sn::laser_spot_visible(env, designator, spot, seeker, 20000.0, fov,
                                 tilted_axis(fov - 0.001)) == 1.0);
    CHECK(sn::laser_spot_visible(env, designator, spot, seeker, 20000.0, fov,
                                 tilted_axis(fov + 0.001)) == 0.0);
    // Zero range: the seeker at the spot (no angle to test), seen if both legs are clear.
    CHECK(sn::laser_spot_visible(env, designator, spot, spot, 20000.0, fov, axis) == 1.0);
}
