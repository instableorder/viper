// W08 P2 sweep acceptance (docs/plans/W08-scenarios-and-telemetry.md):
// "The sweep of test_round matches direct fly_out calls at three grid points."
//
// The interpretation, stated plainly because test_round is unguided. test_round
// has GuidanceKind::None, so fly_out ignores its target (there is no engagement:
// reaches is false, miss is NaN) and launch_zone's reach brackets never straddle
// — its r_max, r_no_escape and r_min are all NaN, the straddle guard's honest
// "no boundary within the search range". There is no finite r_max to invent, and
// this test does not invent one: it asserts the boundaries ARE NaN. What fly_out
// still answers honestly for an unguided round is the fall — time is the time at
// the interpolated ground crossing and speed is the end-state speed (the W14
// release cue reads exactly these). So the sound reading of the acceptance is:
// at three grid points the sweep's fly_out-derived columns (time, end speed) are
// bit-identical to what a direct fly_out call at that grid point returns, and the
// reach boundaries are NaN exactly where the straddle guard says they are.
//
// How each test meets the acceptance, and how it is kept sound:
//   * the core test runs the engine (run_point) at three grid points and, for
//     each, rebuilds the exact representative fly the engine flew (the engine's
//     geometry at the engine's reported fly_range) and calls fly_out directly —
//     a fresh call, not the engine's stored value — then requires time, speed,
//     reaches and end to be bit-identical. That catches any post-processing, a
//     wrong fly range or a non-default step the engine might hide behind the
//     table. It also pins the NaN boundaries and that the shot ends on the
//     ground with a positive time of flight;
//   * the geometry test pins the aspect convention independently of the fly-out:
//     head-on flies at the shooter, beam flies north, tail-on flees, the shooter
//     is level at the grid's speed, and the target sits at the grid's range;
//   * the guided test exercises the other fly-range branch — a weapon with a
//     finite r_max flies its representative shot AT r_max, and that shot matches
//     a direct fly_out at r_max — so the r_max-is-NaN branch is not the only
//     path under test.
#include "../weapons/sweep_engine.hpp"
#include "guidance_test_support.hpp"
#include "test_harness.hpp"

#include <viper/sim/geo.hpp>
#include <viper/weapons/flyout.hpp>
#include <viper/weapons/library.hpp>
#include <viper/weapons/munition.hpp>
#include <viper/world/environment.hpp>

#include <cmath>
#include <cstddef>
#include <string>
#include <utility>
#include <vector>

using namespace viper;
namespace wp = viper::weapons;
namespace sw = viper::sweep;

namespace {

// The flat plane at 0 m (the Environment default): a height is a height above
// ground, the same geometry the sweep tool flies.
world::Environment flat_env() {
    return world::Environment{};
}

const wp::WeaponDefinition& test_round_def() {
    static const wp::WeaponLibrary lib(data_dir() / "weapons");
    static const std::uint16_t type = type_of(lib, "test_round");
    static const wp::WeaponDefinition& def = lib[type];
    return def;
}

// The scratch guided weapon the W07 launch-zone acceptance uses: a copy of the
// shipped test_missile (a motor, rail launch, no_escape_g 9, a 0.5 s / 50 m
// fuze) with plain ProNav guidance and a 20 m trigger radius, so r_max is a real
// energy-limited boundary rather than a miss-clause or loft artefact.
std::vector<std::pair<std::string, std::string>> guided_edits() {
    return {{"@guidance", "pronav"}, {"trigger_radius", "20"}};
}

}  // namespace

VIPER_TEST("sweep: the test_round sweep matches direct fly_out calls at three grid points") {
    const wp::WeaponDefinition& def = test_round_def();
    const world::Environment env = flat_env();
    const double target_range = 20000.0;

    // Three grid points with distinct launch states (altitude and shooter speed
    // differ, so the falls differ). test_round is unguided, so the aspect and
    // target speed do not change the fall — fly_out ignores the target.
    const std::vector<sw::GridPoint> points = {
        sw::GridPoint{2000.0, 250.0, 0.0, 250.0},
        sw::GridPoint{5000.0, 300.0, 90.0, 250.0},
        sw::GridPoint{8000.0, 350.0, 180.0, 100.0},
    };

    for (const sw::GridPoint& p : points) {
        const sw::PointResult r = sw::run_point(def, env, p, target_range);

        // The straddle guard, honestly: an unguided round has no finite reach
        // boundary, so all three are NaN — not zero, not a fabricated edge.
        CHECK(std::isnan(r.r_min));
        CHECK(std::isnan(r.r_no_escape));
        CHECK(std::isnan(r.r_max));
        // With no finite r_max the representative shot is flown at the target
        // range (the only meaningful range for a round with no envelope).
        CHECK(r.fly_range == target_range);

        // Rebuild the exact representative fly the engine flew and call fly_out
        // directly — a fresh call, not the engine's stored value — and require
        // the fly_out-derived columns to be bit-identical. This is the plan's
        // acceptance: the sweep matches direct fly_out calls.
        const sw::Geometry g = sw::build_geometry(p, target_range);
        const wp::FlyoutTarget tgt = sw::straight_target(g, r.fly_range);
        const wp::FlyoutResult direct = wp::fly_out(def, env, g.launch, tgt);
        CHECK(direct.time == r.time);
        CHECK(direct.speed == r.speed);
        CHECK(direct.reaches == r.reaches);
        CHECK(direct.end == r.end);

        // The fall is real: a positive time of flight, a positive end speed, and
        // the flight ended on the ground (not a timeout or a step shortfall).
        CHECK(r.time > 0.0);
        CHECK(r.speed > 0.0);
        CHECK(!std::isnan(r.time));
        CHECK(!std::isnan(r.speed));
        CHECK(r.end == wp::end_reason::kGround);
        // An unguided round never reaches (fly_out sets reaches false for None).
        CHECK(!r.reaches);
    }

    // The three points give three distinct falls (the launch states differ), so
    // the comparison above is not three copies of one number.
    const sw::PointResult a = sw::run_point(def, env, points[0], target_range);
    const sw::PointResult b = sw::run_point(def, env, points[1], target_range);
    const sw::PointResult c = sw::run_point(def, env, points[2], target_range);
    CHECK(a.time != b.time);
    CHECK(b.time != c.time);
    CHECK(a.time != c.time);
}

VIPER_TEST("sweep: the grid geometry follows the documented aspect convention") {
    const sim::Angle lat = sim::degrees(sw::kSiteLatDeg);
    const sim::Angle lon = sim::degrees(sw::kSiteLonDeg);
    const sim::geo::NedFrame ned = sim::geo::ned_frame(lat, lon);
    const double target_range = 15000.0;
    const double ts = 300.0;

    // Head-on (aspect 0): the target flies at the shooter, straight along -LOS.
    const sw::Geometry head_on =
        sw::build_geometry(sw::GridPoint{3000.0, 280.0, 0.0, ts}, target_range);
    CHECK(head_on.los == ned.east);                               // the line of sight is due east
    CHECK(sim::dot(head_on.target_velocity, head_on.los) < 0.0);  // toward the shooter
    CHECK(std::abs(sim::dot(head_on.target_velocity, ned.north)) < 1e-9);  // no beam component
    CHECK(std::abs(sim::norm(head_on.target_velocity) - ts) < 1e-9);

    // Beam (aspect 90): the target flies north, perpendicular to the LOS.
    const sw::Geometry beam =
        sw::build_geometry(sw::GridPoint{3000.0, 280.0, 90.0, ts}, target_range);
    CHECK(std::abs(sim::dot(beam.target_velocity, beam.los)) < 1e-9);  // no along-LOS component
    CHECK(sim::dot(beam.target_velocity, ned.north) > 0.0);            // north
    CHECK(std::abs(sim::norm(beam.target_velocity) - ts) < 1e-9);

    // Tail-on (aspect 180): the target flees, straight along +LOS.
    const sw::Geometry tail_on =
        sw::build_geometry(sw::GridPoint{3000.0, 280.0, 180.0, ts}, target_range);
    CHECK(sim::dot(tail_on.target_velocity, tail_on.los) > 0.0);  // away from the shooter
    CHECK(std::abs(sim::dot(tail_on.target_velocity, ned.north)) < 1e-9);
    CHECK(std::abs(sim::norm(tail_on.target_velocity) - ts) < 1e-9);

    // The shooter is level at the grid's speed, flying east.
    CHECK(std::abs(sim::norm(head_on.shooter.velocity) - 280.0) < 1e-9);
    CHECK(std::abs(sim::dot(head_on.shooter.velocity, ned.down)) < 1e-9);  // horizontal
    CHECK(sim::dot(head_on.shooter.velocity, ned.east) > 0.0);             // east

    // The target sits at the grid's range along the LOS, at the shooter's
    // altitude (the LOS is horizontal, so the height does not change).
    CHECK(std::abs(sim::norm(head_on.target.ecef - head_on.shooter.ecef) - target_range) < 1e-6);
    CHECK(std::abs(sim::dot(head_on.target.ecef - head_on.shooter.ecef, ned.down)) < 1e-6);

    // The launch state is the shooter's own (the predictor adds the launch
    // kind's eject kick from it).
    CHECK(head_on.launch.ecef == head_on.shooter.ecef);
    CHECK(head_on.launch.velocity == head_on.shooter.velocity);
    CHECK(head_on.launch.attitude == head_on.shooter.attitude);
}

VIPER_TEST("sweep: a guided weapon flies the representative shot at r_max") {
    // The other fly-range branch: a weapon with a finite r_max flies its
    // representative shot AT r_max (not at the target range), and that shot
    // matches a direct fly_out at r_max. The W07 launch-zone geometry: a beam
    // target at 50 m/s is slow enough that the reach predicate stays monotonic
    // in range, so the bracket straddles and r_max is a real boundary.
    const Fixture f("w08_sweep_guided", guided_edits(), {}, "test_missile");
    const wp::WeaponDefinition& def = (*f.lib)[type_of(*f.lib, "w08_sweep_guided")];
    const world::Environment env = flat_env();
    const double target_range = 20000.0;
    const sw::GridPoint p{3000.0, 300.0, 90.0, 50.0};

    const sw::PointResult r = sw::run_point(def, env, p, target_range);
    CHECK(!std::isnan(r.r_max));  // a finite reach boundary
    CHECK(r.r_max > 0.0);
    // The representative shot is flown at r_max, not at the target range.
    CHECK(r.fly_range == r.r_max);

    // Rebuild the fly at r_max and call fly_out directly: bit-identical.
    const sw::Geometry g = sw::build_geometry(p, target_range);
    const wp::FlyoutTarget tgt = sw::straight_target(g, r.fly_range);
    const wp::FlyoutResult direct = wp::fly_out(def, env, g.launch, tgt);
    CHECK(direct.time == r.time);
    CHECK(direct.speed == r.speed);
    CHECK(direct.reaches == r.reaches);
    CHECK(direct.end == r.end);
    CHECK(r.time > 0.0);
}