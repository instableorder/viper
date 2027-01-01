#include <viper/ai/leg.hpp>
#include <viper/ai/pilot.hpp>
#include <viper/ai/steer.hpp>
#include <viper/avionics/navigation.hpp>
#include <viper/core/dmath.hpp>
#include <viper/core/log.hpp>
#include <viper/flight/manoeuvre.hpp>
#include <viper/fm/table.hpp>
#include <viper/sim/geo.hpp>
#include <viper/sim/tick.hpp>
#include <viper/world/components.hpp>

#include <algorithm>
#include <bit>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <map>
#include <string>

namespace viper::ai {

namespace dm = core::dm;

namespace {

constexpr double kRadPerDeg = 0.017453292519943295;
constexpr double kFoot = 0.3048;           // m
constexpr double kMile = 1852.0;           // m
constexpr double kKnot = 1852.0 / 3600.0;  // m/s
// Each pilot decides at the rate of the Tactical group, but on a tick of its own: a decision over
// terrain takes ten times as long as flying a tick.
constexpr std::uint32_t kThinkTicks =
    sim::kGroupDivisor[static_cast<std::size_t>(sim::RateGroup::Tactical)];
constexpr double kThinkSeconds = sim::kTickSeconds * kThinkTicks;

std::uint64_t fingerprint_of(const std::map<std::string, double>& values) {
    std::uint64_t h = 0xcbf29ce484222325ULL;  // FNV-1a
    const auto add = [&h](std::uint64_t byte) { h = (h ^ byte) * 0x100000001b3ULL; };
    for (const auto& [key, value] : values) {
        for (const char c : key) {
            add(static_cast<unsigned char>(c));
        }
        for (int shift = 0; shift < 64; shift += 8) {
            add((std::bit_cast<std::uint64_t>(value) >> shift) & 0xffU);
        }
    }
    return h;
}

// Where a jet is and how it moves, as its own instruments would say.
struct Flying {
    sim::geo::NedFrame ned;
    sim::Vec3 up;
    double altitude = 0.0;     // m above mean sea level
    double track = 0.0;        // rad true, over the ground
    double speed = 0.0;        // m/s, true airspeed
    double calibrated = 0.0;   // m/s, airspeed
    double most_load = 0.0;    // g it could pull now
    double speeding_up = 0.0;  // m/s^2
};

Flying flying_of(const world::Kinematics& k, const fm::FlightData& air,
                 const world::Environment& env, const PilotData& d) {
    const sim::geo::Geodetic at = sim::geo::to_geodetic(k.ecef);
    Flying f;
    f.ned = sim::geo::ned_frame(at.latitude, at.longitude);
    f.up = -f.ned.down;
    f.altitude = at.height.si() - env.atmosphere().geoid_undulation;
    f.track = dm::atan2(sim::dot(k.velocity, f.ned.east), sim::dot(k.velocity, f.ned.north));
    f.calibrated = air.cas;
    f.most_load = d.ground.most_load(air.qbar / (air.mass * fm::kG0));
    const sim::Vec3 through_air = k.velocity - env.wind_ecef(k.ecef);
    f.speed = sim::norm(through_air);
    f.speeding_up = f.speed > 1.0 ? sim::dot(k.acceleration, through_air) / f.speed : 0.0;
    return f;
}

// Where a task wants the jet to go.
struct Course {
    double track = 0.0;     // rad true, over the ground
    double altitude = 0.0;  // m above mean sea level
    double climb = 0.0;     // m/s: how the altitude itself changes
    double steepest = 0.0;  // rad
    double side = 0.0;      // m/s^2: a turn it needs all the time
    double slow = 0.0;      // m/s too slow
};

double level_size(double north, double east) {
    return std::sqrt(north * north + east * east);
}

double side_of(double bank) {
    return fm::kG0 * dm::tan(bank);
}

// The climb, m/s, that the ground ahead asks for, along the way the jet is about to turn: over what
// is higher than the jet on a straight line, and down to what is lower so that it can still level
// off.
double climb_for_ground(const Course& c, const world::Kinematics& k, const Flying& now,
                        double ground_speed, const world::Environment& env, const PilotData& d) {
    constexpr double kStep = 1.0;      // s
    constexpr double kLevelOff = 1.5;  // m/s^2
    double track = now.track;
    double wanted = c.track;
    const double turn = side_of(d.bank) / ground_speed * kStep;
    sim::Vec3 ecef = k.ecef;
    double least = -1e9;
    const int steps = static_cast<int>(d.keep_look / kStep);
    for (int i = 1; i <= steps; ++i) {
        const double t = kStep * i;
        wanted += c.side / ground_speed * kStep;
        track += std::clamp(dm::wrap_pi(wanted - track), -turn, turn);
        ecef += (now.ned.north * dm::cos(track) + now.ned.east * dm::sin(track)) *
                (ground_speed * kStep);
        const double missing = d.keep - env.height_above_ground(ecef);
        const double later = missing > 0.0 ? 0.0 : 0.5 * kLevelOff * t * t;
        least = std::max(least, (missing - later) / t);
    }
    return least;
}

void fly(const Course& c, Pilot& p, flight::Manoeuvre& m, const world::Kinematics& k,
         const Flying& now, const world::Environment& env, const PilotData& d) {
    const double speed = std::max(sim::norm(k.velocity), 1.0);
    const double steepest = dm::sin(c.steepest);
    // No climb without g to spare, which means speed for its weight, and with still fewer it goes
    // down to get some. Where the ground is in the way it does not do that, but climb over it
    // without them it cannot either.
    const double spare =
        std::clamp((now.most_load - d.climb_none) / (d.climb_full - d.climb_none), -0.5, 1.0);
    const double most = steepest * spare * speed;
    const double to_altitude =
        c.climb + climb_to(c.altitude - now.altitude, d.climb_time, d.climb_load);
    const double over_ground = climb_for_ground(c, k, now, speed, env, d);
    const double climb = std::clamp(
        std::max(std::min(to_altitude, most), std::min(over_ground, std::max(most, 0.0))) / speed,
        -steepest, steepest);
    // turn_towards() turns in proportion to what is missing: a turn that goes on has to aim ahead.
    // And never past abeam: the shortest way to what lies behind is not a level one.
    constexpr double kMostAside = 1.2;  // rad
    const double aim = dm::wrap_pi(c.track + c.side / speed * d.turn_time - now.track);
    const double track = now.track + std::clamp(aim, -kMostAside, kMostAside);
    const sim::Vec3 level = now.ned.north * dm::cos(track) + now.ned.east * dm::sin(track);
    const sim::Vec3 wanted = level * dm::cos(dm::asin(climb)) + now.up * climb;
    const Lift lift =
        turn_towards(k.velocity, wanted, now.up,
                     {.time = d.turn_time, .side = side_of(d.bank), .vertical = d.climb_load});
    m.lift = lift.direction;
    m.load = lift.load;
    m.upright = true;

    // Out when much too fast, in again when nearly done.
    constexpr double kBrakeOut = 15.0;  // m/s too fast
    constexpr double kBrakeIn = 3.0;
    m.speed_brake = -c.slow > (m.speed_brake ? kBrakeIn : kBrakeOut);
    const double throttle =
        p.held_throttle + c.slow * d.throttle_gain - now.speeding_up * d.throttle_damping;
    m.throttle = std::clamp(throttle, 0.0, 1.0);
    if (throttle == m.throttle) {  // at a stop, more of it would only have to be taken back
        p.held_throttle =
            std::clamp(p.held_throttle + c.slow * d.throttle_integral * kThinkSeconds, 0.0, 1.0);
    }
}

Course hold(const Pilot& p, const Flying& now, const PilotData& d) {
    return {.track = p.track,
            .altitude = p.altitude,
            .steepest = d.climb_angle,
            .slow = p.speed - now.speed};
}

// --- route -----------------------------------------------------------------------

struct End {  // of a leg
    Place place;
    double altitude = 0.0;  // m above mean sea level
};

End end_of(const avionics::NavigationState& nav, std::size_t i) {
    return {{nav.lat_deg[i], nav.lon_deg[i]}, nav.altitude_ft[i] * kFoot};
}

// Where the leg to the selected steerpoint begins.
End begin_of(const Pilot& p, const avionics::NavigationState& nav) {
    return nav.selected > 0 ? end_of(nav, nav.selected - 1U)
                            : End{{p.begin_lat_deg, p.begin_lon_deg}, p.begin_altitude};
}

// How far before the selected steerpoint the jet turns to the next one.
double lead(const Pilot& p, const avionics::NavigationState& nav, const OnLeg& at,
            double ground_speed, const PilotData& d) {
    const auto turn = static_cast<std::uint8_t>(mission::Steerpoint::Kind::Turn);
    if (nav.selected + 1 >= nav.count || nav.kind[nav.selected] != turn) {
        return 0.0;
    }
    const End here = end_of(nav, nav.selected);
    const End next = end_of(nav, nav.selected + 1U);
    const double angle =
        dm::wrap_pi(on_leg(ecef_of(here.place), here.place, next.place).course - at.end_course);
    const double radius = ground_speed * ground_speed / side_of(d.bank);
    // To the right of the route a right turn comes earlier, a left turn later.
    constexpr double kMostHalf = 1.0;  // rad
    const double aside = p.side * dm::tan(std::clamp(angle / 2.0, -kMostHalf, kMostHalf));
    return turn_lead(angle, radius, d.route_cut) + ground_speed * d.route_roll + aside;
}

// To the left around the last steerpoint.
Course circle(const Pilot& p, const avionics::NavigationState& nav, const world::Kinematics& k,
              const Flying& now, double ground_speed, const PilotData& d) {
    const End centre = end_of(nav, nav.selected);
    const sim::Vec3 away = k.ecef - ecef_of(centre.place);
    const double north = sim::dot(away, now.ned.north);
    const double east = sim::dot(away, now.ned.east);
    const double radius = ground_speed * ground_speed / side_of(d.circle_bank) + p.side;
    const double too_far = level_size(north, east) - radius;
    constexpr double kMostAcross = 1.4;  // rad
    const double inward =
        std::clamp(dm::atan2(too_far, ground_speed * d.route_time), -kMostAcross, kMostAcross);
    return {.track = dm::atan2(east, north) - dm::kHalfPi - inward,
            .altitude = centre.altitude,
            .steepest = d.route_climb_angle,
            .side = -ground_speed * ground_speed / radius};
}

Course route(Pilot& p, avionics::NavigationState& nav, const world::Kinematics& k,
             const Flying& now, const PilotData& d) {
    const double ground_speed = std::max(
        level_size(sim::dot(k.velocity, now.ned.north), sim::dot(k.velocity, now.ned.east)), 1.0);
    OnLeg at = on_leg(k.ecef, begin_of(p, nav).place, end_of(nav, nav.selected).place);
    while (!p.arrived && at.left <= lead(p, nav, at, ground_speed, d)) {
        if (nav.selected + 1 < nav.count) {
            ++nav.selected;
            at = on_leg(k.ecef, begin_of(p, nav).place, end_of(nav, nav.selected).place);
        } else {
            p.arrived = true;
        }
    }

    Course c;
    if (p.arrived) {
        c = circle(p, nav, k, now, ground_speed, d);
    } else {
        // Back to the line at an angle, but not before the jet points roughly along it: otherwise
        // it might turn the long way round.
        const double off = dm::wrap_pi(at.course - now.track);
        const double back = dm::atan2(at.across - p.side, ground_speed * d.route_time);
        c.track = at.course - std::clamp(back, -d.route_intercept, d.route_intercept) *
                                  std::max(0.0, dm::cos(off));
        const double from = begin_of(p, nav).altitude;
        const double to = end_of(nav, nav.selected).altitude;
        const double share = 1.0 - at.left / at.length;
        c.altitude = from + (to - from) * std::clamp(share, 0.0, 1.0);
        c.climb = share > 0.0 && share < 1.0 ? (to - from) / at.length * ground_speed : 0.0;
        c.steepest = d.route_climb_angle;
    }
    const double wanted = nav.speed_kt[nav.selected] * kKnot;
    // What calibrated airspeed is missing, in true airspeed.
    const double too_slow =
        (d.slowest - now.calibrated) * now.speed / std::max(now.calibrated, 1.0);
    c.slow = std::max(wanted - ground_speed, too_slow);
    return c;
}

}  // namespace

PilotData PilotData::load(const std::filesystem::path& ai_dir) {
    std::map<std::string, double> c = fm::load_constants(ai_dir / "f16_pilot.csv");
    PilotData d;
    d.turn_time = fm::constant(c, "fly_turn_time");
    d.bank = fm::constant(c, "fly_bank") * kRadPerDeg;
    d.climb_time = fm::constant(c, "fly_climb_time");
    d.climb_load = fm::constant(c, "fly_climb_load") * fm::kG0;
    d.climb_angle = fm::constant(c, "hold_climb_angle") * kRadPerDeg;
    d.throttle_gain = fm::constant(c, "fly_throttle_gain");
    d.throttle_integral = fm::constant(c, "fly_throttle_integral");
    d.throttle_damping = fm::constant(c, "fly_throttle_damping");
    d.slowest = fm::constant(c, "slowest") * kKnot;
    d.climb_none = fm::constant(c, "climb_none");
    d.climb_full = fm::constant(c, "climb_full");
    d.keep = fm::constant(c, "keep") * kFoot;
    d.keep_look = fm::constant(c, "keep_look");
    d.route_climb_angle = fm::constant(c, "route_climb_angle") * kRadPerDeg;
    d.route_time = fm::constant(c, "route_time");
    d.route_intercept = fm::constant(c, "route_intercept") * kRadPerDeg;
    d.route_cut = fm::constant(c, "route_cut") * kMile;
    d.route_roll = fm::constant(c, "route_roll");
    d.circle_bank = fm::constant(c, "circle_bank") * kRadPerDeg;
    d.ground = GroundData::load(c, ai_dir / "f16_load.csv");
    for (std::size_t i = 0; i < d.ground.most_load.x.size(); ++i) {
        c.emplace("load at " + std::to_string(i), d.ground.most_load.x[i]);
        c.emplace("load " + std::to_string(i), d.ground.most_load.y[i]);
    }
    d.fingerprint = fingerprint_of(c);
    return d;
}

Pilots::Pilots(sim::World& world, flight::Flight& flight, const std::filesystem::path& data_dir)
    : flight_(flight), data_(PilotData::load(data_dir / "ai")) {
    world.ecs().register_component<Pilot>();
    world.add_system(sim::RateGroup::Physics, "ai.pilots", [this](sim::World& w) { think(w); });
    world.on_loaded([this](sim::World& w) {
        w.ecs().each<Pilot>([&](sim::Entity, const Pilot& p) {
            if (p.data != data_.fingerprint) {
                VIPER_LOG_WARN("ai",
                               "an AI pilot was saved with other values than those of "
                               "data/ai/f16_*.csv: it will fly differently");
            }
        });
    });
}

sim::Entity Pilots::spawn(sim::World& world, const flight::Spawn& spawn) {
    if (!(spawn.altitude > 0.0)) {
        VIPER_LOG_ERROR("ai", "an AI pilot can only begin in the air");
        return {};
    }
    const sim::Entity jet = flight_.spawn_ai(world, spawn);
    sim::Ecs& ecs = world.ecs();
    const world::Environment& env = flight_.environment();
    const Flying now =
        flying_of(ecs.get<world::Kinematics>(jet),
                  flight_.jet(ecs.sim_id(jet))->flight_data(env.atmosphere()), env, data_);
    std::uint32_t pilots = 0;
    ecs.each<Pilot>([&pilots](sim::Entity, const Pilot&) { ++pilots; });
    Pilot p;
    p.turn = pilots % kThinkTicks;
    p.track = now.track;
    p.altitude = now.altitude;
    p.speed = now.speed;
    p.held_throttle = ecs.get<flight::Manoeuvre>(jet).throttle;
    p.data = data_.fingerprint;
    ecs.add<Pilot>(jet, p);
    return jet;
}

void Pilots::fly_route(sim::World& world, sim::Entity jet, const mission::Route& route, int number,
                       double side) const {
    if (route.empty()) {
        return;
    }
    avionics::Navigation::load(world, world.ecs().sim_id(jet), route, number);
    const world::Kinematics& k = world.ecs().get<world::Kinematics>(jet);
    const sim::geo::Geodetic here = sim::geo::to_geodetic(k.ecef);
    const sim::geo::NedFrame ned = sim::geo::ned_frame(here.latitude, here.longitude);
    const double track = dm::atan2(sim::dot(k.velocity, ned.east), sim::dot(k.velocity, ned.north));
    const sim::Vec3 right = ned.east * dm::cos(track) - ned.north * dm::sin(track);
    const sim::geo::Geodetic begin = sim::geo::to_geodetic(k.ecef - right * side);
    Pilot& p = world.ecs().get<Pilot>(jet);
    p.task = Task::Route;
    p.begin_lat_deg = sim::to_degrees(begin.latitude);
    p.begin_lon_deg = sim::to_degrees(begin.longitude);
    p.begin_altitude = here.height.si() - flight_.environment().atmosphere().geoid_undulation;
    p.side = side;
    p.arrived = false;
}

void Pilots::think(sim::World& world) const {
    const world::Environment& env = flight_.environment();
    const auto turn = static_cast<std::uint32_t>(world.tick() % kThinkTicks);
    world.ecs().each<Pilot, flight::Manoeuvre, world::Kinematics>(
        [&](sim::Entity e, Pilot& p, flight::Manoeuvre& m, const world::Kinematics& k) {
            const sim::SimId id = world.ecs().sim_id(e);
            const fm::F16* const jet = flight_.jet(id);
            if (p.turn != turn || jet == nullptr) {
                return;
            }
            const fm::FlightData air = jet->flight_data(env.atmosphere());
            const Flying now = flying_of(k, air, env, data_);
            avionics::NavigationState* const nav =
                p.task == Task::Route ? avionics::Navigation::of(world, id) : nullptr;
            fly(nav != nullptr ? route(p, *nav, k, now, data_) : hold(p, now, data_), p, m, k, now,
                env, data_);
            p.recovering = keep_clear(p.recovering, m, k, air, env, data_.ground);
        });
}

}  // namespace viper::ai
