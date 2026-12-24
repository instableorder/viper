// Munition-dynamics regression (W05, extended W14 P3): one recorded
// trajectory per W14 family, written as a 0.1 s trace and compared against
// the golden trace by tools/ci/weapons_regression_check.py. The flights go
// through the real path (sim::World, flat Environment, WeaponLibrary from
// data/weapons, SeekerSystem / GuidanceSystem / MunitionSystem), so the
// golden pins the systems, the integrator, the atmosphere and the family
// data together. Any change to one of them shows up as a trace difference;
// intended changes are accepted by regenerating the golden (see the
// docstring of the check script).
//
// Families, all released level due east except as noted:
//   test_round: the W05 round at 1 000, 5 000 and 10 000 m AGL, 300 m/s
//               (rounds 0..2);
//   gravel:     gravel_medium from 1 500 m at 250 m/s, the shipped GRAVEL
//               definition (round 0);
//   beam:       beam_light from 1 500 m at 250 m/s, laser spot 3 000 m east
//               on the ground, designator 1 000 m west of the release;
//   drift:      drift from 1 500 m at 250 m/s, fixed aim point 3 000 m
//               east on the ground, seeded through LaunchState at spawn.
//
//   viper_weapons_regression OUT.csv
//
// The release (documented here and in the check script):
//   * point: 36.6 N, 115.5 W (the unit tests' site), over the flat plane at
//     0 m (the Environment default), so height above ground = altitude AGL;
//   * test_round altitudes 1 000, 5 000 and 10 000 m AGL (0 m would end
//     the flight on the first tick); the other families release at 1 500 m;
//   * level: the velocity is horizontal in the local NED frame, due east,
//     300 m/s for test_round (about Mach 0.9 at sea level; M 0.94 at 5 km
//     and M 1.0002 at 10 km, so round 2 starts just past the Mach 1
//     breakpoint of cd0_off.csv — breakpoint coverage, not a purely
//     subsonic release) and 250 m/s for the other families. All are
//     launch-kind Eject rounds: they add 5 m/s along body down, so the
//     release is level in the carrier's velocity and the round starts
//     5 m/s downward;
//   * the ballistic rounds have no motor, no guidance and no random draws
//     (the world's streams are never advanced by them), max_flight_time
//     120 s and min_speed 0; the flights end on the ground, the check
//     script fails the run if any other end reason shows.
//
// Columns: family, round (index within its family), t, phase (flight |
// impact), ECEF
// x y z, height above ground, speed and Mach as the system left them. The t = 0
// row is the release, before the first step, so its speed and Mach are still
// 0 (the PointMass fields are written by step_body). Speed and Mach lag the
// position by one tick in every row: step_body stores the start-of-step air
// data, so a row shows the speed the round had entering the step it was
// printed at (the golden's 298.897 at t = 0.1 is 39 steps of drag, not 40).
// The last row of a round is the impact row: the state at the tick that ended
// the flight.
//
// No events, no presentation, no wall clock. The rounds are spawned in
// altitude order into one world and flown together.
#include <viper/sim/components.hpp>
#include <viper/sim/geo.hpp>
#include <viper/sim/vec.hpp>
#include <viper/sim/world.hpp>
#include <viper/weapons/guidance.hpp>
#include <viper/weapons/library.hpp>
#include <viper/weapons/munition.hpp>
#include <viper/weapons/seeker.hpp>
#include <viper/world/components.hpp>
#include <viper/world/environment.hpp>

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <filesystem>
#include <vector>

using namespace viper;
namespace wp = viper::weapons;

namespace {

constexpr double kLatDeg = 36.6;
constexpr double kLonDeg = -115.5;
constexpr double kDeg = 0.017453292519943295;
constexpr double kReleaseSpeed = 300.0;                               // m/s, horizontal
constexpr std::array<double, 3> kAltitudes{1000.0, 5000.0, 10000.0};  // m AGL
constexpr sim::Tick kPrintEvery = sim::kBaseRateHz / 10;              // 0.1 s
constexpr sim::Tick kMaxTicks = sim::Tick{200} * sim::kBaseRateHz;    // far past any flight

// Rotation with these body axes (ECEF unit vectors) as a quaternion (the
// unit harness's helper, copied: only the launch direction depends on it).
sim::Quat quat_from_axes(const sim::Vec3& x, const sim::Vec3& y, const sim::Vec3& z) {
    const double tr = x.x + y.y + z.z;
    sim::Quat q;
    if (tr > 0.0) {
        const double s = std::sqrt(tr + 1.0) * 2.0;
        q = {0.25 * s, (y.z - z.y) / s, (z.x - x.z) / s, (x.y - y.x) / s};
    } else if (x.x > y.y && x.x > z.z) {
        const double s = std::sqrt(1.0 + x.x - y.y - z.z) * 2.0;
        q = {(y.z - z.y) / s, 0.25 * s, (y.x + x.y) / s, (z.x + x.z) / s};
    } else if (y.y > z.z) {
        const double s = std::sqrt(1.0 + y.y - x.x - z.z) * 2.0;
        q = {(z.x - x.z) / s, (y.x + x.y) / s, 0.25 * s, (z.y + y.z) / s};
    } else {
        const double s = std::sqrt(1.0 + z.z - x.x - y.y) * 2.0;
        q = {(x.y - y.x) / s, (z.x + x.z) / s, (z.y + y.z) / s, 0.25 * s};
    }
    return sim::normalized(q);
}

struct Round {
    const char* family = "";
    std::size_t index = 0;  // round within its family
    sim::SimId id;
    bool done = false;
};

}  // namespace

int main(int argc, char** argv) {
    if (argc < 2) {
        std::fprintf(stderr, "usage: viper_weapons_regression OUT.csv\n");
        return 2;
    }
    const wp::WeaponLibrary lib(std::filesystem::path(VIPER_DATA_DIR) / "weapons");
    const auto type = lib.find("test_round");
    const auto gravel = lib.find("gravel_medium");
    const auto beam = lib.find("beam_light");
    const auto drift = lib.find("drift");
    if (!type.has_value() || !gravel.has_value() || !beam.has_value() || !drift.has_value()) {
        std::fprintf(
            stderr,
            "test_round, gravel_medium, beam_light or drift is not in the weapon library\n");
        return 2;
    }

    sim::World world(21);
    sim::register_engine_components(world.ecs());
    world::register_components(world.ecs());
    wp::register_components(world.ecs());
    const world::Environment env;  // ISA, no wind, flat plane at 0 m
    wp::SeekerSystem seekers(world, env, lib);
    wp::GuidanceSystem guidance(world, env, lib);
    wp::MunitionSystem system(world, env, lib);

    const sim::Angle lat = sim::radians(kLatDeg * kDeg);
    const sim::Angle lon = sim::radians(kLonDeg * kDeg);
    const sim::geo::NedFrame ned = sim::geo::ned_frame(lat, lon);
    // Body x east, z as near local down as it can be (the unit harness's rule).
    const sim::Vec3 x = ned.east;
    const sim::Vec3 z = sim::normalized(ned.down - x * sim::dot(ned.down, x));
    auto ground_point = [&](double east_m) {
        sim::Vec3 p = sim::geo::to_ecef({lat, lon, sim::metres(0.0)}) + x * east_m;
        for (int i = 0; i < 4; ++i) {
            sim::Vec3 up;
            const double h = env.ground().height_above(p, up);
            if (std::abs(h) < 1e-9) {
                break;
            }
            p -= up * h;
        }
        return p;
    };
    auto make_launch = [&](double altitude, double speed) {
        wp::LaunchState ls;
        ls.ecef = sim::geo::to_ecef({lat, lon, sim::metres(altitude)});
        ls.attitude = quat_from_axes(x, sim::cross(z, x), z);
        ls.velocity = x * speed;
        ls.launcher = sim::SimId{77};
        ls.side = 1;
        return ls;
    };

    std::vector<Round> rounds;
    for (std::size_t i = 0; i < kAltitudes.size(); ++i) {
        rounds.push_back({"test_round", i,
                          world.ecs().sim_id(wp::spawn_munition(
                              world, lib, *type, make_launch(kAltitudes[i], kReleaseSpeed))),
                          false});
    }
    rounds.push_back(
        {"gravel", 0,
         world.ecs().sim_id(wp::spawn_munition(world, lib, *gravel, make_launch(1500.0, 250.0))),
         false});
    const sim::Vec3 spot = ground_point(3000.0);
    const sim::Entity des =
        world.ecs().create<world::Kinematics, world::Emitter, world::Designation>();
    world.ecs().get<world::Kinematics>(des).ecef =
        sim::geo::to_ecef({lat, lon, sim::metres(1500.0)}) - x * 1000.0;
    world::Emitter& em = world.ecs().get<world::Emitter>(des);
    em.kind = world::emitter::kLaser;
    em.on = 1;
    world::Designation& dg = world.ecs().get<world::Designation>(des);
    dg.kind = world::designation::kLaserSpot;
    dg.point_ecef = spot;
    rounds.push_back(
        {"beam", 0,
         world.ecs().sim_id(wp::spawn_munition(world, lib, *beam, make_launch(1500.0, 250.0))),
         false});
    wp::LaunchState drift_launch = make_launch(1500.0, 250.0);
    drift_launch.aim_point = spot;
    drift_launch.has_aim_point = true;
    rounds.push_back({"drift", 0,
                      world.ecs().sim_id(wp::spawn_munition(world, lib, *drift, drift_launch)),
                      false});

    std::FILE* out = std::fopen(argv[1], "wb");
    if (!out) {
        return 2;
    }

    std::fprintf(out, "family,round,t,phase,x_m,y_m,z_m,alt_agl_m,speed,mach\n");
    auto row = [&](const Round& r, double t, const char* phase, const wp::PointMass& s) {
        std::fprintf(out, "%s,%zu,%.4f,%s,%.4f,%.4f,%.4f,%.4f,%.6f,%.8f\n", r.family, r.index, t,
                     phase, s.ecef.x, s.ecef.y, s.ecef.z, env.height_above_ground(s.ecef), s.speed,
                     s.mach);
    };

    std::size_t open = rounds.size();
    while (open > 0 && world.tick() <= kMaxTicks) {
        const sim::Tick tick = world.tick();
        if (tick % kPrintEvery == 0) {
            // State at the start of the tick: t = 0 is the release.
            for (std::size_t i = 0; i < rounds.size(); ++i) {
                if (rounds[i].done) {
                    continue;
                }
                const wp::MunitionBody& b =
                    world.ecs().get<wp::MunitionBody>(world.ecs().find(rounds[i].id));
                if (b.phase != wp::phase::kDead) {
                    row(rounds[i], sim::seconds(tick), "flight", b.s);
                }
            }
        }
        world.step();
        for (std::size_t i = 0; i < rounds.size(); ++i) {
            if (rounds[i].done) {
                continue;
            }
            const wp::MunitionBody& b =
                world.ecs().get<wp::MunitionBody>(world.ecs().find(rounds[i].id));
            if (b.phase == wp::phase::kDead) {
                // The impact row: the state the flight ended in, at the tick
                // that ended it (not on the 0.1 s grid).
                if (b.end_reason != wp::end_reason::kGround) {
                    std::fprintf(stderr, "round %zu ended with reason %u, not ground\n", i,
                                 static_cast<unsigned>(b.end_reason));
                    std::fclose(out);
                    return 1;
                }
                row(rounds[i], sim::seconds(world.tick()), "impact", b.s);
                rounds[i].done = true;
                --open;
            }
        }
    }
    if (std::fclose(out) != 0) {
        return 2;
    }
    if (open > 0) {
        std::fprintf(stderr, "%zu round(s) still flying after the tick limit\n", open);
        return 1;
    }
    std::printf(
        "weapons regression: %zu rounds (test_round, gravel, beam, drift) flown to the ground\n",
        rounds.size());
    return 0;
}
