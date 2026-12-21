// The reach-envelope sweep engine (W08 P2, docs/plans/W08-scenarios-and-telemetry.md
// "Sweep tool"). The engine turns one weapon definition into a grid of launch
// zones and representative fly-outs; the CLI (tests/weapons/sweep_tool.cpp)
// parses the grid flags, prints the table and writes the CSV, and the
// acceptance test (tests/unit/test_sweep.cpp) drives it directly.
//
// What a sweep is. For each grid point — a shooter altitude, a shooter speed,
// a target aspect and a target speed — the engine builds the shooter's and the
// target's kinematics at the fixed test site, calls launch_zone for the three
// reach boundaries (r_min, r_no_escape, r_max), and calls fly_out once more for
// the representative shot's time of flight and end speed. Everything here is
// the pure arithmetic W07 already exposes: no world step, no seeker, no RNG, no
// wall clock — launch_zone and fly_out are deterministic, and the grid is
// walked in a fixed order (altitude, shooter speed, aspect, target speed, the
// innermost), so a sweep is bit-identical run to run (DR-02).
//
// The geometry (fixed, and the same for every grid point):
//   * the site is 36.6 N, 115.5 W — the repository's unit-test site — over the
//     flat plane at 0 m (the Environment default), so a height is a height
//     above ground;
//   * the shooter flies due east at the grid's altitude (AGL) and speed; its
//     attitude is level (body x east, z as near local down as it can be square
//     to x), the release attitude a designated release gives;
//   * the line of sight shooter→target is due east, and the target sits at the
//     grid's target range along it, at the shooter's altitude;
//   * the target's aspect is the angle between its course and the line of sight
//     from the target to the shooter: 0° is head-on (the target flies at the
//     shooter, -LOS), 90° is beam (north, perpendicular), 180° is tail-on (the
//     target flees, +LOS). The velocity direction is
//     -cos(aspect)·LOS + sin(aspect)·north, so the three named aspects land
//     exactly on those directions.
//
// The representative shot. launch_zone answers "where is the envelope?"; the
// plan also wants "time of flight and end speed", which needs a range to fly
// at. The engine flies fly_out at r_max when r_max is finite — the
// envelope-edge shot, the worst case the reach describes — and at the grid's
// target range when r_max is NaN. r_max is NaN for a round with no finite
// reach within the search bracket: an unguided definition (GuidanceKind::None
// never satisfies reaches, so the bisection's bracket never straddles) or one
// too weak to reach. For those the target range is the only meaningful range,
// and the row's fly_range column says which range the time and end speed refer
// to, so a NaN boundary is never hidden behind a plausible-looking number.
// The shot is flown against a STRAIGHT target (no evasion turn): r_max is the
// straight-target boundary, so the representative shot is the straight one.
//
// One caveat on r_max itself, so the reaches column is not misread: launch_zone
// bisects for it and returns the midpoint of its final ~24 m bracket (12
// halvings of [1 km, 100 km]), so r_max is a boundary accurate to only ~±12 m
// and that midpoint is never itself tested by the reaches predicate. The
// representative shot is flown at exactly that range, so the reaches and
// end_reason columns there are an edge sample that may read true or false; the
// boundary columns come straight from launch_zone and are unaffected.
//
// The unguided caveat, stated plainly because the acceptance turns on it. For
// GuidanceKind::None the target is ignored by fly_out (there is no engagement:
// no closest approach, reaches is false, miss is NaN). What fly_out still
// answers honestly is the fall: time is the time at the interpolated ground
// crossing and speed is the end-state speed (the W14 release cue reads exactly
// these). So a test_round sweep reports NaN reach boundaries — there is no
// finite r_max to invent — alongside a real time of flight and end speed for
// the fall. That is the sound reading of "the sweep matches direct fly_out
// calls": the fly_out-derived columns are genuine fly_out outputs, and the
// boundary columns are NaN exactly where the straddle guard says they are.
#pragma once

#include <viper/sim/geo.hpp>
#include <viper/sim/units.hpp>
#include <viper/sim/vec.hpp>
#include <viper/weapons/definition.hpp>
#include <viper/weapons/flyout.hpp>
#include <viper/weapons/munition.hpp>
#include <viper/world/components.hpp>
#include <viper/world/environment.hpp>

#include <cmath>
#include <cstdint>
#include <vector>

namespace viper::sweep {

// The fixed test site (degrees). The shooter flies due east over the flat plane
// at 0 m; the line of sight is east.
inline constexpr double kSiteLatDeg = 36.6;
inline constexpr double kSiteLonDeg = -115.5;

// One grid point, in SI with degrees for the aspect: the four swept parameters.
struct GridPoint {
    double shooter_alt = 0.0;    // m above ground
    double shooter_speed = 0.0;  // m/s, due east
    double aspect = 0.0;         // deg: 0 head-on, 90 beam, 180 tail-on
    double target_speed = 0.0;   // m/s
};

// The resolved grid axes (the CLI expands lists and ranges into these). The
// sweep walks them in this nesting order, innermost last.
struct GridAxes {
    std::vector<double> alts;            // m AGL
    std::vector<double> shooter_speeds;  // m/s
    std::vector<double> aspects;         // deg
    std::vector<double> target_speeds;   // m/s
};

// The shooter's and target's kinematics, the launch state and the line of sight
// for one grid point. build_geometry fills it; straight_target places a target
// at any range along the LOS.
struct Geometry {
    world::Kinematics shooter{};
    world::Kinematics target{};     // at target_range along the LOS
    weapons::LaunchState launch{};  // the shooter's own state (the predictor's release)
    sim::Vec3 los{};                // unit, shooter→target (east at the site)
    sim::Vec3 target_velocity{};    // from the aspect
};

// One grid point's result: the four parameters, the three boundaries, the range
// the representative shot was flown at, and that shot's time of flight, end
// speed, reach flag and end reason. A boundary that is NaN means "no boundary
// within the search range" (the straddle guard) — printed as NaN, never zero.
struct PointResult {
    double shooter_alt = 0.0;
    double shooter_speed = 0.0;
    double aspect = 0.0;
    double target_speed = 0.0;
    double target_range = 0.0;
    double r_min = 0.0;        // m, the fuze-arming floor (NaN: none in range)
    double r_no_escape = 0.0;  // m, the evading-target ceiling (NaN: none in range)
    double r_max = 0.0;        // m, the straight-target ceiling (NaN: none in range)
    double fly_range = 0.0;    // m, the range fly_out was flown at
    double time = 0.0;         // s, fly_out.time (the time of flight)
    double speed = 0.0;        // m/s, fly_out.speed (the end speed)
    bool reaches = false;      // whether the representative shot reaches
    std::uint8_t end = 0;      // the fly_out end reason (end_reason::*)
};

// Rotation with these body axes (ECEF unit vectors) as a quaternion: body x
// forward, z down, y = cross(z, x). The repository's convention, as in
// weapons_regression.cpp and scenario_runner.cpp.
inline sim::Quat quat_from_axes(const sim::Vec3& x, const sim::Vec3& y, const sim::Vec3& z) {
    const double tr = x.x + y.y + z.z;
    sim::Quat q;
    if (tr > 0.0) {
        const double s = std::sqrt(tr + 1.0) * 2.0;
        q = {0.25 * s, (y.z - z.y) / s, (z.x - x.z) / s, (x.y - y.x) / s};
    } else if (x.x > y.y && x.x > z.z) {
        const double s = std::sqrt(1.0 + x.x - y.y - z.z) * 2.0;
        q = {(y.z - z.y) / s, 0.25 * s, (x.y - y.x) / s, (z.x - x.z) / s};
    } else if (y.y > z.z) {
        const double s = std::sqrt(1.0 + y.y - x.x - z.z) * 2.0;
        q = {(z.x - x.z) / s, 0.25 * s, (y.x + x.y) / s, (x.y - y.x) / s};
    } else {
        const double s = std::sqrt(1.0 + z.z - x.x - y.y) * 2.0;
        q = {(x.y - y.x) / s, (z.x - x.z) / s, 0.25 * s, (y.y - x.x) / s};
    }
    return sim::normalized(q);
}

// The attitude that points body x along `forward` (a horizontal-ish ECEF
// direction), roll as level as it goes: z as near local down as it can be
// square to x. Pointing straight up or down has no level roll; any square axis
// will do (the launch kind's eject kick is along body down, so this only sets
// the kick's direction for a vertical release, which the grid never makes).
inline sim::Quat level_attitude(const sim::geo::NedFrame& ned, const sim::Vec3& forward) {
    const sim::Vec3 x = sim::normalized(forward);
    sim::Vec3 z = ned.down - x * sim::dot(ned.down, x);
    if (sim::norm(z) < 1e-6) {
        z = ned.north - x * sim::dot(ned.north, x);
    }
    z = sim::normalized(z);
    return quat_from_axes(x, sim::cross(z, x), z);
}

// The geometry for one grid point at `target_range`. The shooter is level at
// the grid's altitude flying east; the target sits at target_range along the
// east LOS at the shooter's altitude, flying the aspect's course. The launch
// state is the shooter's own — fly_out applies the launch kind's eject kick
// exactly as a live release does.
inline Geometry build_geometry(const GridPoint& p, double target_range) {
    const sim::Angle lat = sim::degrees(kSiteLatDeg);
    const sim::Angle lon = sim::degrees(kSiteLonDeg);
    const sim::geo::NedFrame ned = sim::geo::ned_frame(lat, lon);
    Geometry g;
    g.shooter.ecef = sim::geo::to_ecef({lat, lon, sim::metres(p.shooter_alt)});
    g.shooter.velocity = ned.east * p.shooter_speed;
    g.shooter.attitude = level_attitude(ned, ned.east);
    g.los = ned.east;
    g.target.ecef = g.shooter.ecef + g.los * target_range;
    // aspect 0 head-on (-LOS), 90 beam (north), 180 tail-on (+LOS).
    const double a = sim::degrees(p.aspect).si();
    g.target_velocity = (g.los * (-std::cos(a)) + ned.north * std::sin(a)) * p.target_speed;
    g.target.velocity = g.target_velocity;
    if (p.target_speed != 0.0) {
        g.target.attitude = level_attitude(ned, g.target_velocity);
    }
    g.launch.ecef = g.shooter.ecef;
    g.launch.velocity = g.shooter.velocity;
    g.launch.attitude = g.shooter.attitude;
    return g;
}

// A straight (non-evading) target at `range` along the LOS from the shooter,
// flying the geometry's target course. This is the target fly_out measures the
// representative shot against.
inline weapons::FlyoutTarget straight_target(const Geometry& g, double range) {
    weapons::FlyoutTarget t;
    t.ecef = g.shooter.ecef + g.los * range;
    t.velocity = g.target_velocity;
    return t;  // turn_g 0, turn_axis 0, turn_until 0, accel 0: straight
}

// One grid point: the launch zone plus the representative fly_out. The
// boundaries come from launch_zone; the representative shot is flown at r_max
// when it is finite and at target_range otherwise (a NaN r_max: no finite reach
// within the search bracket), against a straight target. r_max is a ~±12 m
// bisection midpoint, so the reaches/end_reason sample at exactly it is an edge
// that may read either way (the fly-range note above).
inline PointResult run_point(const weapons::WeaponDefinition& def, const world::Environment& env,
                             const GridPoint& p, double target_range) {
    const Geometry g = build_geometry(p, target_range);
    const weapons::LaunchZone zone = weapons::launch_zone(def, env, g.shooter, g.target);
    const double fly_range = std::isnan(zone.r_max) ? target_range : zone.r_max;
    const weapons::FlyoutResult out =
        weapons::fly_out(def, env, g.launch, straight_target(g, fly_range));
    PointResult r;
    r.shooter_alt = p.shooter_alt;
    r.shooter_speed = p.shooter_speed;
    r.aspect = p.aspect;
    r.target_speed = p.target_speed;
    r.target_range = target_range;
    r.r_min = zone.r_min;
    r.r_no_escape = zone.r_no_escape;
    r.r_max = zone.r_max;
    r.fly_range = fly_range;
    r.time = out.time;
    r.speed = out.speed;
    r.reaches = out.reaches;
    r.end = out.end;
    return r;
}

// The whole grid, walked in the fixed order altitude → shooter speed → aspect →
// target speed (innermost last), so the rows come out in a deterministic order.
inline std::vector<PointResult> run_grid(const weapons::WeaponDefinition& def,
                                         const world::Environment& env, const GridAxes& axes,
                                         double target_range) {
    std::vector<PointResult> out;
    for (const double alt : axes.alts) {
        for (const double ss : axes.shooter_speeds) {
            for (const double asp : axes.aspects) {
                for (const double ts : axes.target_speeds) {
                    out.push_back(run_point(def, env, GridPoint{alt, ss, asp, ts}, target_range));
                }
            }
        }
    }
    return out;
}

}  // namespace viper::sweep