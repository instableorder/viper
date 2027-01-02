// AI pilots on routes: how near they pass the steerpoints, when, how high, and whether the ground
// gets in the way.
#include "bench.hpp"

#include <viper/ai/pilot.hpp>
#include <viper/avionics/navigation.hpp>
#include <viper/core/dmath.hpp>
#include <viper/mission/route.hpp>
#include <viper/mission/timetable.hpp>

#include <algorithm>
#include <cmath>
#include <optional>
#include <string>
#include <vector>

namespace viper::ai_bench {

namespace {

namespace dm = core::dm;
using mission::Steerpoint;

constexpr double kMile = 1852.0;  // m

// A ridge from west to east, 5,900 ft above the plain and 30 degrees steep.
class Ridge final : public sim::Ground {
public:
    static constexpr double kCrest = 36.9;  // deg north
    [[nodiscard]] double height_above(const sim::Vec3& ecef, sim::Vec3& up) const override {
        const sim::geo::Geodetic g = sim::geo::to_geodetic(ecef);
        up = -sim::geo::ned_frame(g.latitude, g.longitude).down;
        const double away = std::abs(g.latitude.si() * kDegPerRad - kCrest) * 60.0 * kMile / 5000.0;
        const double slope = away < 1.0 ? dm::cos(away * dm::kHalfPi) : 0.0;
        return g.height.si() - (570.0 + 1800.0 * slope * slope);
    }
    [[nodiscard]] bool line_of_sight(const sim::Vec3&, const sim::Vec3&) const override {
        return true;
    }
    [[nodiscard]] sim::SurfaceKind surface_kind(const sim::Vec3&) const override {
        return sim::SurfaceKind::Bare;
    }
};

struct Limits {
    double turn_miss = 1.0;  // NM
    double over_miss = 0.1;  // NM, initial point and target
    double late =
        10.0;  // s, a leg against the timetable, which knows no corners and no slowing down
    double altitude = 200.0;  // ft, off the line away from the turns
    double side = 0.0;        // m, how far to the right of the route it flies
    double lowest = 0.0;      // ft above the ground
};

bool fly(const Options& o, const char* name, const mission::Route& route, std::size_t from,
         double wind_kt, const sim::Ground& ground, const Limits& limits) {
    constexpr double kBegin = 18.5 * 3600.0;
    constexpr double kCircle = 360.0;  // s, at the end
    const mission::Timetable table = mission::timetable(route, kBegin);

    Range range(o, wind_kt, &ground);
    sim::Ecs& ecs = range.world.ecs();
    flight::Spawn spawn;
    spawn.lat_deg = route[from].lat_deg;
    spawn.lon_deg = route[from].lon_deg;
    spawn.altitude = route[from].altitude_ft * kFeet;
    spawn.heading_deg = table.legs[from].way.course_deg;
    spawn.tas = table.legs[from].speed_kt * kKnots;
    const sim::Entity jet = range.flying.pilots.spawn(range.world, spawn);
    range.flying.pilots.fly_route(range.world, jet, mission::with_speeds(route, kBegin),
                                  static_cast<int>(from) + 2, limits.side);
    const sim::SimId id = ecs.sim_id(jet);
    range.log_to(o.acmi.empty() ? "" : o.acmi + "route-" + name + ".acmi");

    struct Pass {
        double miss = 1e9;  // NM
        double at = 0.0;    // s
    };
    std::vector<Pass> passes(route.size());
    double altitude = 0.0;
    double lowest = 1e9;
    double nearest = 1e9;
    double farthest = 0.0;
    double arrived = -1.0;
    bool saved = false;
    while (sim::seconds(range.world.tick()) < 7200.0) {
        range.step();
        if (range.world.tick() % kDecide != 0) {
            continue;
        }
        const double now = sim::seconds(range.world.tick());
        const world::Kinematics& k = ecs.get<world::Kinematics>(jet);
        const ai::Pilot& p = ecs.get<ai::Pilot>(jet);
        const avionics::NavigationState& nav = *avionics::Navigation::of(range.world, id);
        const sim::geo::Geodetic g = sim::geo::to_geodetic(k.ecef);
        Steerpoint here;
        here.lat_deg = g.latitude.si() * kDegPerRad;
        here.lon_deg = g.longitude.si() * kDegPerRad;
        for (std::size_t i = from + 1; i < route.size(); ++i) {
            // The one it goes to, and the one it has just turned at.
            if (i != nav.selected && i + 1 != nav.selected) {
                continue;
            }
            const double miss = mission::way_between(here, route[i]).distance_nm;
            if (miss < passes[i].miss && !(i == nav.selected && p.arrived)) {
                passes[i] = {miss, now};
            }
        }
        lowest =
            std::min(lowest, range.flying.session.environment.height_above_ground(k.ecef) / kFeet);
        saved = saved || p.recovering;
        if (p.arrived) {
            arrived = arrived < 0.0 ? now : arrived;
            if (now > arrived + 0.5 * kCircle) {
                const double away = mission::way_between(here, route.back()).distance_nm;
                nearest = std::min(nearest, away);
                farthest = std::max(farthest, away);
            }
            if (now > arrived + kCircle) {
                break;
            }
            continue;
        }
        // The line in between, away from the corners and where the ground lets it.
        const double left = mission::way_between(here, route[nav.selected]).distance_nm;
        const double behind = mission::way_between(here, route[nav.selected - 1U]).distance_nm;
        if (left > 4.0 && behind > 4.0) {
            const double share = behind / (behind + left);
            const double line = route[nav.selected - 1U].altitude_ft * (1.0 - share) +
                                route[nav.selected].altitude_ft * share;
            altitude = std::max(altitude, std::abs(g.height.si() / kFeet - line));
        }
    }

    double turn_miss = 0.0;
    double over_miss = 0.0;
    double late = 0.0;
    for (std::size_t i = from + 1; i < route.size(); ++i) {
        const bool over = route[i].kind != Steerpoint::Kind::Turn || i + 1 == route.size();
        double& worst = over ? over_miss : turn_miss;
        worst = std::max(worst, passes[i].miss);
        // A turn that begins over the steerpoint is a detour the timetable does not know.
        if (i > from + 1 && route[i - 1].kind == Steerpoint::Kind::Turn) {
            const double took = passes[i].at - passes[i - 1].at;
            const double planned = table.legs[i - 1].arrival_s - table.legs[i - 2].arrival_s;
            if (std::abs(took - planned) > std::abs(late)) {
                late = took - planned;
            }
        }
    }
    std::printf("  %-11s %4.0f  %6.2f %6.2f %6.1f %6.0f %6.0f  %5.2f-%5.2f  %s\n", name, wind_kt,
                turn_miss, over_miss, late, altitude, lowest, nearest, farthest,
                saved ? "yes" : "no");
    bool ok = check(arrived > 0.0, "arrives");
    ok &= check(turn_miss < limits.turn_miss, "turns close to the steerpoints");
    ok &= check(over_miss < limits.over_miss, "flies over initial point, target and the last one");
    ok &= check(std::abs(late) < limits.late, "keeps to the timetable");
    ok &= check(altitude < limits.altitude, "keeps to the line in altitude");
    ok &= check(lowest > limits.lowest, "stays clear of the ground");
    ok &= check(!saved, "needs no saving");
    ok &= check(farthest - nearest < 0.2, "circles at the end");
    return ok;
}

Steerpoint at(double north, double east, double altitude_ft) {
    Steerpoint s;
    s.lat_deg = north;
    s.lon_deg = east;
    s.altitude_ft = altitude_ft;
    return s;
}

}  // namespace

bool all_routes(const Options& o) {
    std::printf("routes\n  %-11s %4s  %6s %6s %6s %6s %6s  %11s  %s\n", "", "wind", "turn", "over",
                "late s", "ft off", "lowest", "circle NM", "saved");
    std::string error;
    const std::optional<mission::Plan> plan =
        mission::load_plan(o.data / "routes" / "ranges.route", error);
    if (!plan) {
        return check(false, error);
    }
    mission::Route ranges = plan->route;
    // The last leg is a landing; until they can do that, it ends above the field.
    ranges.back().altitude_ft = 5000.0;
    ranges.back().speed_kt = 300.0;
    const sim::FlatGround plain{570.0};
    bool ok = fly(o, "ranges", ranges, 1, 0.0, plain, {});
    ok &= fly(o, "ranges-wind", ranges, 1, 20.0, plain, {});
    const mission::Route sharp{at(36.0, -115.0, 15000.0), at(36.6, -115.0, 15000.0),
                               at(36.1, -114.63, 15000.0), at(36.1, -114.0, 15000.0)};
    ok &= fly(o, "sharp", sharp, 0, 0.0, plain, {.late = 60.0});
    // The third wingman, half a mile to the right of it all.
    ok &= fly(o, "sharp-right", sharp, 0, 0.0, plain,
              {.turn_miss = 1.5, .over_miss = 0.6, .late = 60.0, .side = 900.0});
    ok &= fly(o, "close",
              {at(36.0, -115.0, 15000.0), at(36.4, -115.0, 15000.0), at(36.417, -114.964, 15000.0),
               at(36.7, -114.964, 15000.0)},
              0, 0.0, plain, {.late = 30.0});
    const Ridge ridge;
    ok &= fly(o, "ridge", {at(36.5, -115.0, 6000.0), at(37.5, -115.0, 6000.0)}, 0, 0.0, ridge,
              {.altitude = 1e9, .lowest = 900.0});
    return ok;
}

}  // namespace viper::ai_bench
