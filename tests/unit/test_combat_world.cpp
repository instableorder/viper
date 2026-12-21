// The world module (game/world): aspect, the environment queries, line of
// sight on the Ground interface, the sim clock and the jet as an ordinary
// entity, saved and loaded.
#include "test_harness.hpp"

#include <viper/core/dmath.hpp>
#include <viper/fm/atmosphere.hpp>
#include <viper/session/session.hpp>
#include <viper/sim/geo.hpp>
#include <viper/sim/ground.hpp>
#include <viper/sim/snapshot.hpp>
#include <viper/sim/sun.hpp>
#include <viper/sim/world.hpp>
#include <viper/terrain/service.hpp>
#include <viper/terrain/theatre.hpp>
#include <viper/world/aspect.hpp>
#include <viper/world/components.hpp>
#include <viper/world/environment.hpp>

#include <array>
#include <cmath>
#include <filesystem>
#include <string>
#include <vector>

using namespace viper;
namespace geo = sim::geo;

namespace {

bool near(double a, double b, double tol = 1e-9) {
    return std::abs(a - b) <= tol;
}

// A direction at `deg` from the body x axis (in the x-y plane).
sim::Vec3 look_at_angle(double deg) {
    const double a = deg * core::dm::kPi / 180.0;
    return {core::dm::cos(a), core::dm::sin(a), 0.0};
}

sim::Vec3 point(double lat_deg, double lon_deg, double height) {
    return geo::to_ecef({sim::degrees(lat_deg), sim::degrees(lon_deg), sim::metres(height)});
}

}  // namespace

VIPER_TEST("world: aspect weights at 0, 45, 90 and 180 degrees") {
    // The look direction runs from the sensor to the entity: along the body
    // x axis (0 deg) the sensor is behind the entity and sees the tail; against
    // it (180 deg) the sensor is ahead and sees the nose.
    const sim::Quat level{};
    const auto at = [&](double deg) { return world::aspect_weights(look_at_angle(deg), level); };
    const auto tail = at(0.0);
    CHECK(near(tail[0], 0.0) && near(tail[1], 0.0) && near(tail[2], 1.0));
    const auto beam = at(90.0);
    CHECK(near(beam[0], 0.0) && near(beam[1], 1.0) && near(beam[2], 0.0));
    const auto nose = at(180.0);
    CHECK(near(nose[0], 1.0) && near(nose[1], 0.0) && near(nose[2], 0.0));
    const auto rear_quarter = at(45.0);
    CHECK(near(rear_quarter[0], 0.0) && near(rear_quarter[1], 0.5) && near(rear_quarter[2], 0.5));
    const auto front_quarter = at(135.0);
    CHECK(near(front_quarter[0], 0.5) && near(front_quarter[1], 0.5) &&
          near(front_quarter[2], 0.0));
    for (const double deg : {0.0, 17.0, 45.0, 90.0, 123.0, 180.0}) {
        const auto w = at(deg);
        CHECK(near(w[0] + w[1] + w[2], 1.0));
    }
    // The attitude turns the nose: yawed 90 deg, a look along ECEF x is the beam.
    const sim::Quat yawed{core::dm::cos(core::dm::kQuarterPi), 0.0, 0.0,
                          core::dm::sin(core::dm::kQuarterPi)};
    const auto side = world::aspect_weights({1.0, 0.0, 0.0}, yawed);
    CHECK(near(side[1], 1.0, 1e-12));
    // blend picks the weighted value.
    CHECK(near(world::blend({2.0, 6.0, 3.0}, {0.0, 0.5, 0.5}), 4.5));
}

VIPER_TEST("world: flat ground line of sight follows the curvature of the Earth") {
    const sim::FlatGround ground{0.0};
    const sim::Vec3 a = point(36.0, -115.0, 10.0);
    // 100 km north at 10 m: the horizon is about 11 km away from each end.
    CHECK(!ground.line_of_sight(a, point(36.0 + 100.0 / 111.2, -115.0, 10.0)));
    // 2 km north at 10 m: clear.
    CHECK(ground.line_of_sight(a, point(36.0 + 2.0 / 111.2, -115.0, 10.0)));
    // 100 km apart but high enough: clear. An end below the plane: blocked.
    CHECK(ground.line_of_sight(point(36.0, -115.0, 3000.0),
                               point(36.0 + 100.0 / 111.2, -115.0, 3000.0)));
    CHECK(!ground.line_of_sight(a, point(36.0 + 2.0 / 111.2, -115.0, -5.0)));
    CHECK(ground.surface_kind(a) == sim::SurfaceKind::Bare);
}

namespace {

const terrain::Theatre& nellis() {
    static terrain::Theatre t;
    static const bool opened = [] {
        std::string err;
        return t.open(std::filesystem::path(VIPER_DATA_DIR) / "terrain" / "nellis-test", err);
    }();
    CHECK(opened);
    return t;
}

}  // namespace

VIPER_TEST("world: terrain line of sight across a ridge in the Nellis test theatre") {
    const terrain::EnvironmentService env{nellis()};
    const sim::Ground& ground = env;  // through the engine interface
    // Two points in the valley with a rise about 7 m high between them.
    const auto at = [&](double lat, double lon, double agl) {
        return point(lat, lon, env.height(sim::degrees(lat), sim::degrees(lon)) + agl);
    };
    const double lat_a = 36.2240, lon_a = -115.0320, lat_b = 36.2340, lon_b = -115.0200;
    CHECK(!ground.line_of_sight(at(lat_a, lon_a, 2.0), at(lat_b, lon_b, 2.0)));
    CHECK(ground.line_of_sight(at(lat_a, lon_a, 60.0), at(lat_b, lon_b, 60.0)));
    // The same answer through the environment.
    const world::Environment e{env, fm::Atmosphere{}};
    CHECK(!e.line_of_sight(at(lat_a, lon_a, 2.0), at(lat_b, lon_b, 2.0)));
    // Surface kinds: the middle of runway 03L/21R is paved.
    CHECK(e.surface_kind(at(0.5 * ((36.0 + 13.601667 / 60.0) + (36.0 + 14.854833 / 60.0)),
                            -0.5 * ((115.0 + 2.808167 / 60.0) + (115.0 + 1.45 / 60.0)), 0.0)) ==
          sim::SurfaceKind::Paved);
}

VIPER_TEST("world: environment answers from the ground and the atmosphere") {
    const sim::FlatGround ground{500.0};
    fm::Atmosphere atm;
    atm.geoid_undulation = -30.0;
    atm.wind_ned = {10.0, 0.0, 0.0};  // blowing north
    world::Environment e{ground, atm};
    const sim::Vec3 p = point(36.0, -115.0, 1530.0);  // 1,560 m above mean sea level
    const fm::Air air = e.air(p);
    CHECK(near(air.pressure, fm::isa(1560.0).pressure, 1e-6));
    CHECK(near(e.height_above_ground(p), 1030.0, 1e-3));
    const geo::NedFrame f = geo::ned_frame(sim::degrees(36.0), sim::degrees(-115.0));
    CHECK(sim::norm(e.down(p) - f.down) < 1e-12);
    CHECK(sim::norm(e.wind_ecef(p) - f.north * 10.0) < 1e-6);
    CHECK(e.transmission(p, point(36.1, -115.0, 3000.0), world::Band::Infrared) == 1.0);
    CHECK(e.line_of_sight(p, point(36.02, -115.0, 1600.0)));
    // Without a ground the environment uses its own plane.
    world::Environment own;
    own.set_flat_elevation(500.0);
    CHECK(near(own.height_above_ground(p), 1030.0, 1e-3));
}

namespace {

std::filesystem::path data_dir() {
    return std::filesystem::path(VIPER_DATA_DIR);
}

}  // namespace

VIPER_TEST("world: the clock gives the sun for the sim date, also after a time command") {
    sim::World w{7};
    session::Session s{w, data_dir(), nullptr};
    flight::Spawn spawn;
    spawn.epoch_days = sim::days_since_j2000(2026, 6, 21, 20.0);
    s.flight.populate(w, spawn);
    w.run_until(1200);
    const double days = spawn.epoch_days + 1200.0 / 400.0 / 86400.0;
    const sim::Vec3 expected = sim::sun_direction_ecef(days);
    const sim::Vec3 sun = s.environment.sun_direction(w);
    CHECK(sim::norm(sun - expected) < 1e-12);
    CHECK(s.flight.view(w).sim_days == days);  // what the renderer is given

    // A time command moves the clock at the tick it is stamped for.
    const double wanted = sim::days_since_j2000(2026, 6, 22, 5.0);
    CHECK(w.submit(
        {w.tick(), world::command::kSetEpoch, 0, wanted - world::sim_days(0.0, w.tick())}));
    w.run_until(1201);
    CHECK(near(s.flight.view(w).sim_days, wanted + 1.0 / 400.0 / 86400.0, 1e-9));

    // The sun moves as sim time passes: ten sim minutes later it has turned.
    const sim::Vec3 before = s.environment.sun_direction(w);
    w.run_until(1201 + 400 * 600);
    CHECK(sim::norm(s.environment.sun_direction(w) - before) > 1e-3);
}

namespace {

struct JetWorld {
    sim::World world{0xC0DE};
    session::Session session{world, data_dir(), nullptr};
};

}  // namespace

VIPER_TEST("world: the jet is an ordinary entity with shared components") {
    JetWorld j;
    flight::Spawn spawn;
    spawn.altitude = 3000.0;
    spawn.tas = 200.0;
    spawn.lat_deg = 36.5;
    spawn.lon_deg = -115.5;
    j.session.flight.populate(j.world, spawn);
    j.world.run_until(400);
    int jets = 0;
    j.world.ecs().each<world::Kinematics, world::Signature, world::Health>(
        [&](sim::Entity, world::Kinematics& k, world::Signature& sig, world::Health& h) {
            ++jets;
            const flight::JetView v = j.session.flight.view(j.world);
            CHECK(k.ecef == v.ecef && k.velocity == v.velocity && k.attitude == v.attitude);
            CHECK(sig.heat > 0.0 && sig.category == world::category::kAir);
            CHECK(sig.heat_aspect[world::kTail] > sig.heat_aspect[world::kNose]);
            CHECK(sig.skin_heat >= 0.0);
            CHECK(h.value > 0.0 && h.dead == 0);
            // In steady flight the acceleration is small next to gravity.
            CHECK(sim::norm(k.acceleration) < 30.0);
        });
    CHECK(jets == 1);
}

VIPER_TEST(
    "world: the jet's Health death is flagged in the JetView, a reload to a living Health clears "
    "it") {
    JetWorld j;
    flight::Spawn spawn;
    spawn.altitude = 3000.0;
    spawn.tas = 200.0;
    spawn.lat_deg = 36.5;
    spawn.lon_deg = -115.5;
    j.session.flight.populate(j.world, spawn);
    j.world.run_until(400);
    CHECK(!j.session.flight.view(j.world).dead);  // alive: no flag
    const std::vector<std::uint8_t> snap = sim::save_snapshot(j.world);
    // A burst takes the last Health — here set directly; in the session
    // worlds the fuze does it. The vehicle step watches the Health: the flag
    // follows it (and the death is logged once, on the rising edge).
    j.world.ecs().each<world::Health>([&](sim::Entity, world::Health& h) {
        h.value = 0.0;
        h.dead = 1;
    });
    j.world.step();
    CHECK(j.session.flight.view(j.world).dead);
    j.world.run_until(404);  // still dead: the flag holds
    CHECK(j.session.flight.view(j.world).dead);
    // The pre-death snapshot restored: a living Health clears the flag.
    CHECK(sim::load_snapshot(j.world, snap).ok);
    j.world.step();
    CHECK(!j.session.flight.view(j.world).dead);
}

VIPER_TEST("world: engine heat follows the power setting") {
    const auto heat_at = [](double throttle) {
        JetWorld j;
        flight::Spawn spawn;
        spawn.altitude = 3000.0;
        spawn.tas = 200.0;
        spawn.lat_deg = 36.5;
        spawn.lon_deg = -115.5;
        j.session.flight.populate(j.world, spawn);
        (void)j.world.submit({0, flight::command::kAxis, flight::axis::kThrottle, throttle});
        j.world.run_until(sim::Tick{400} * 6);
        double heat = -1.0;
        j.world.ecs().each<world::Signature>(
            [&](sim::Entity, world::Signature& s) { heat = s.heat; });
        return heat;
    };
    const double idle = heat_at(0.0);
    const double mil = heat_at(0.77);
    const double ab = heat_at(1.0);
    CHECK(idle < mil && mil < ab);
}

VIPER_TEST("world: a snapshot with the shared components loads to the same hash") {
    JetWorld a;
    flight::Spawn spawn;
    spawn.altitude = 3000.0;
    spawn.tas = 200.0;
    spawn.lat_deg = 36.5;
    spawn.lon_deg = -115.5;
    spawn.epoch_days = sim::days_since_j2000(2026, 3, 1, 12.0);
    a.session.flight.populate(a.world, spawn);
    a.world.run_until(800);
    const std::vector<std::uint8_t> bytes = sim::save_snapshot(a.world);

    JetWorld b;
    CHECK(sim::load_snapshot(b.world, bytes).ok);
    CHECK(b.world.state_hash() == a.world.state_hash());
    CHECK(sim::norm(b.session.environment.sun_direction(b.world) -
                    a.session.environment.sun_direction(a.world)) == 0.0);
    a.world.run_until(1600);
    b.world.run_until(1600);
    CHECK(b.world.state_hash() == a.world.state_hash());
}

VIPER_TEST("world: a recorded set-time command gives the same state on every run") {
    const auto fly = [](bool with_command, bool submit_late) {
        JetWorld j;
        flight::Spawn spawn;
        spawn.altitude = 3000.0;
        spawn.tas = 200.0;
        spawn.lat_deg = 36.5;
        spawn.lon_deg = -115.5;
        j.session.flight.populate(j.world, spawn);
        const sim::Command c{500, world::command::kSetEpoch, 0,
                             sim::days_since_j2000(2026, 12, 1, 6.0)};
        if (with_command && !submit_late) {
            CHECK(j.world.submit(c));  // queued up front, as a replay does
        }
        j.world.run_until(400);
        if (with_command && submit_late) {
            CHECK(j.world.submit(c));  // submitted live
        }
        j.world.run_until(1200);
        return j.world.state_hash();
    };
    CHECK(fly(true, false) == fly(true, true));
    CHECK(fly(true, false) != fly(false, false));
}
