#include "flying.hpp"
#include "runway.hpp"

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
#include <viper/sim/units.hpp>
#include <viper/world/components.hpp>

#include <algorithm>
#include <bit>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <map>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace viper::ai {

namespace dm = core::dm;

namespace {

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

// Where a task wants the jet to go.
struct Course {
    double track = 0.0;     // rad true, over the ground
    double altitude = 0.0;  // m above mean sea level
    double climb = 0.0;     // m/s: how the altitude itself changes
    double steepest = 0.0;  // rad
    double side = 0.0;      // m/s^2: a turn it needs all the time
    double slow = 0.0;      // m/s too slow
};

void fly(const Course& c, Pilot& p, flight::Manoeuvre& m, const world::Kinematics& k,
         const Flying& now, const world::Environment& env, const PilotData& d) {
    const double speed = now.path_speed;
    const double steepest = dm::sin(c.steepest);
    // It climbs only with g to spare, which means speed for its weight, and with too few it goes
    // down to get some. Ground in the way keeps it from going down, but cannot make it climb then.
    const double spare =
        std::clamp((now.most_load - d.climb_none) / (d.climb_full - d.climb_none), -0.5, 1.0);
    const double most = steepest * spare * speed;
    const double to_altitude =
        c.climb + climb_to(c.altitude - now.altitude, d.climb_time, d.climb_load);
    const double over_ground = climb_for_ground(c.track, c.side, k, now, env, d);
    const double climb = std::clamp(
        std::max(std::min(to_altitude, most), std::min(over_ground, std::max(most, 0.0))) / speed,
        -steepest, steepest);
    // turn_towards() turns in proportion to the error, so a steady turn has to aim ahead. Never
    // past abeam: the shortest way to what lies behind is not level.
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

    set_throttle(m, p, c.slow, now.speeding_up, d.brake_at, d);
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
    return {{nav.lat_deg[i], nav.lon_deg[i]}, nav.altitude_ft[i] * sim::kMetresPerFoot};
}

// Where the leg to the selected steerpoint begins.
End begin_of(const Pilot& p, const avionics::NavigationState& nav) {
    return nav.selected > 0 ? end_of(nav, nav.selected - 1U)
                            : End{{p.begin_lat_deg, p.begin_lon_deg}, p.begin_altitude};
}

// How far before the selected steerpoint the jet turns to the next one.
double turn_before(const Pilot& p, const avionics::NavigationState& nav, const OnLeg& at,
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

// To the left around a place.
Course circle(const sim::Vec3& centre, double radius, double altitude, const world::Kinematics& k,
              const Flying& now, double ground_speed, const PilotData& d) {
    const sim::Vec3 away = k.ecef - centre;
    const double north = sim::dot(away, now.ned.north);
    const double east = sim::dot(away, now.ned.east);
    const double too_far = level_size(north, east) - radius;
    constexpr double kMostAcross = 1.4;  // rad
    const double inward =
        std::clamp(dm::atan2(too_far, ground_speed * d.route_time), -kMostAcross, kMostAcross);
    return {.track = dm::atan2(east, north) - dm::kHalfPi - inward,
            .altitude = altitude,
            .steepest = d.route_climb_angle,
            .side = -ground_speed * ground_speed / radius};
}

double level_speed(const world::Kinematics& k, const Flying& now) {
    return std::max(
        level_size(sim::dot(k.velocity, now.ned.north), sim::dot(k.velocity, now.ned.east)), 1.0);
}

Course route(Pilot& p, avionics::NavigationState& nav, const world::Kinematics& k,
             const Flying& now, const PilotData& d) {
    const double ground_speed = level_speed(k, now);
    OnLeg at = on_leg(k.ecef, begin_of(p, nav).place, end_of(nav, nav.selected).place);
    while (!p.arrived && at.left <= turn_before(p, nav, at, ground_speed, d)) {
        if (nav.selected + 1 < nav.count) {
            ++nav.selected;
            at = on_leg(k.ecef, begin_of(p, nav).place, end_of(nav, nav.selected).place);
        } else {
            p.arrived = true;
        }
    }

    Course c;
    if (p.arrived) {
        const End centre = end_of(nav, nav.selected);
        const double radius = ground_speed * ground_speed / side_of(d.circle_bank) + p.side;
        c = circle(ecef_of(centre.place), radius, centre.altitude, k, now, ground_speed, d);
    } else {
        // Back to the line at an angle, but only once the jet points roughly along it: else it
        // might turn the long way round.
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
    const double wanted = nav.speed_kt[nav.selected] * sim::kMetresPerSecondPerKnot;
    // What calibrated airspeed is missing, in true airspeed.
    const double too_slow =
        (d.slowest - now.calibrated) * now.speed / std::max(now.calibrated, 1.0);
    c.slow = std::max(wanted - ground_speed, too_slow);
    return c;
}

// From where the jet is to the steerpoint selected in its computer.
void begin_route(Pilot& p, const world::Kinematics& k, double side, const world::Environment& env) {
    const sim::geo::Geodetic here = sim::geo::to_geodetic(k.ecef);
    const sim::geo::NedFrame ned = sim::geo::ned_frame(here.latitude, here.longitude);
    const double track = dm::atan2(sim::dot(k.velocity, ned.east), sim::dot(k.velocity, ned.north));
    const sim::Vec3 right = ned.east * dm::cos(track) - ned.north * dm::sin(track);
    const sim::geo::Geodetic begin = sim::geo::to_geodetic(k.ecef - right * side);
    p.task = Task::Route;
    p.begin_lat_deg = sim::to_degrees(begin.latitude);
    p.begin_lon_deg = sim::to_degrees(begin.longitude);
    p.begin_altitude = here.height.si() - env.atmosphere().geoid_undulation;
    p.side = side;
    p.arrived = false;
}

// Null when the lead is gone. One who stands on the ground is only if they do not land there.
const world::Kinematics* lead_of(const sim::Ecs& ecs, const Following& f,
                                 const world::Environment& env) {
    constexpr double kStanding = 30.0;  // m/s
    const sim::Entity lead = ecs.find(f.lead);
    if (lead.is_null() || !ecs.has<world::Kinematics>(lead) ||
        (ecs.has<world::Health>(lead) && ecs.get<world::Health>(lead).dead != 0)) {
        return nullptr;
    }
    const world::Kinematics& k = ecs.get<world::Kinematics>(lead);
    const bool stands = sim::norm(k.velocity) < kStanding && on_ground(env, k.ecef);
    return stands ? nullptr : &k;
}

// A lead with a pilot of ours lands when that is their task, the player when the gear comes down
// near the runway.
bool lead_lands(const sim::Ecs& ecs, const Following& f, const Field& field, const RunwayData& d) {
    const sim::Entity lead = ecs.find(f.lead);
    if (lead.is_null() || !ecs.has<world::Kinematics>(lead)) {
        return false;
    }
    if (ecs.has<Pilot>(lead)) {
        return ecs.get<Pilot>(lead).task == Task::Land;
    }
    const sim::Vec3& ecef = ecs.get<world::Kinematics>(lead).ecef;
    const world::OnRunway at = field.line.where(ecef);
    return f.gear_was_up && ecs.has<flight::PilotControls>(lead) &&
           ecs.get<flight::PilotControls>(lead).gear_down &&
           level_size(at.along, at.across) < d.leave && field.height(ecef) < d.leave_height;
}

void begin_landing(Pilot& p) {
    p.task = Task::Land;
    p.phase = RunwayPhase::Circle;
}

// Leaves a lead who lands, and comes back if they change their mind, unless it is too late for
// that.
void land_as_lead_does(const sim::Ecs& ecs, Following& f, Pilot& p, flight::Manoeuvre& m,
                       const world::Kinematics& k, const Field& field, const RunwayData& d) {
    const sim::Entity lead = ecs.find(f.lead);
    f.gear_was_up = f.gear_was_up || (!lead.is_null() && ecs.has<flight::PilotControls>(lead) &&
                                      !ecs.get<flight::PilotControls>(lead).gear_down);
    const bool lands = lead_lands(ecs, f, field, d);
    const bool may_return = p.phase < RunwayPhase::Flare && field.height(k.ecef) > d.decide;
    if (p.task == Task::Follow && lands) {
        begin_landing(p);
    } else if (p.task == Task::Land && !lands && may_return &&
               lead_of(ecs, f, field.env) != nullptr) {
        p.task = Task::Follow;
        m.way = flight::Way::Lift;
        m.gear_down = false;
    }
}

// Those who wait to land and come before this one.
int waiting_before(const sim::Ecs& ecs, sim::SimId id, int number) {
    int waiting = 0;
    ecs.each<Pilot>([&](sim::Entity e, const Pilot& p) {
        const bool before = p.number < number || (p.number == number && ecs.sim_id(e) < id);
        const bool waits = p.phase == RunwayPhase::Circle || p.phase == RunwayPhase::ClimbOut;
        waiting += p.task == Task::Land && waits && before ? 1 : 0;
    });
    return waiting;
}

// Who takes off before this one: the next lower number that is still there, or the lead.
sim::Entity one_before(const sim::Ecs& ecs, const Pilot& p, const Following* f) {
    sim::Entity found{};
    int highest = 1;
    ecs.each<Pilot>([&](sim::Entity e, const Pilot& other) {
        const bool dead = ecs.has<world::Health>(e) && ecs.get<world::Health>(e).dead != 0;
        if (!dead && other.number < p.number && other.number > highest) {
            highest = other.number;
            found = e;
        }
    });
    return found.is_null() && f != nullptr ? ecs.find(f->lead) : found;
}

// The last steerpoint is at the runway, and it is the next.
bool comes_home(const avionics::NavigationState& nav, const Field& field, const sim::Vec3& ecef,
                const RunwayData& d) {
    constexpr double kAtField = 5000.0;  // m
    const auto away = [&field](const sim::Vec3& from) {
        const world::OnRunway at = field.line.where(from);
        return level_size(at.along, at.across);
    };
    return nav.selected + 1 == nav.count &&
           away(ecef_of(end_of(nav, nav.selected).place)) < kAtField &&
           away(ecef) < 2.0 * d.circle_back;
}

// Takes the place of a lead who is gone, if that one followed somebody.
bool follow_next(const sim::Ecs& ecs, Following& f) {
    const sim::Entity lead = ecs.find(f.lead);
    if (lead.is_null() || !ecs.has<Following>(lead)) {
        return false;
    }
    const Following& his = ecs.get<Following>(lead);
    f = {.lead = his.lead, .slot = his.slot};
    return true;
}

// Without a lead: on with the route, or straight on.
void go_on_alone(sim::World& world, sim::SimId id, const Following& f, Pilot& p,
                 const world::Kinematics& k, const Flying& now, const world::Environment& env) {
    avionics::NavigationState* const nav = avionics::Navigation::of(world, id);
    if (nav == nullptr) {
        p.task = Task::Hold;
        p.track = now.track;
        p.altitude = now.altitude;
        p.speed = now.speed;
        return;
    }
    const avionics::NavigationState* const his = avionics::Navigation::of(world, f.lead);
    if (his != nullptr && his->count == nav->count && his->lat_deg == nav->lat_deg &&
        his->lon_deg == nav->lon_deg) {
        nav->selected = his->selected;
    }
    begin_route(p, k, f.slot.right, env);
}

std::vector<std::pair<sim::Entity, Motion>> aircraft_of(const sim::Ecs& ecs) {
    std::vector<std::pair<sim::Entity, Motion>> all;
    ecs.each<world::Kinematics, world::Signature>(
        [&](sim::Entity e, const world::Kinematics& k, const world::Signature& s) {
            if (s.category == world::category::kAir) {
                all.emplace_back(e, motion_of(k));
            }
        });
    return all;
}

}  // namespace

PilotData PilotData::load(const std::filesystem::path& ai_dir) {
    std::map<std::string, double> c = fm::load_constants(ai_dir / "f16_pilot.csv");
    PilotData d;
    d.turn_time = fm::constant(c, "fly_turn_time");
    d.bank = fm::constant(c, "fly_bank") * sim::kRadiansPerDegree;
    d.climb_time = fm::constant(c, "fly_climb_time");
    d.climb_load = fm::constant(c, "fly_climb_load") * fm::kG0;
    d.climb_angle = fm::constant(c, "hold_climb_angle") * sim::kRadiansPerDegree;
    d.throttle_gain = fm::constant(c, "fly_throttle_gain");
    d.throttle_integral = fm::constant(c, "fly_throttle_integral");
    d.throttle_damping = fm::constant(c, "fly_throttle_damping");
    d.brake_at = fm::constant(c, "fly_brake_at");
    d.slowest = fm::constant(c, "slowest") * sim::kMetresPerSecondPerKnot;
    d.climb_none = fm::constant(c, "climb_none");
    d.climb_full = fm::constant(c, "climb_full");
    d.keep = fm::constant(c, "keep") * sim::kMetresPerFoot;
    d.keep_look = fm::constant(c, "keep_look");
    d.route_climb_angle = fm::constant(c, "route_climb_angle") * sim::kRadiansPerDegree;
    d.route_time = fm::constant(c, "route_time");
    d.route_intercept = fm::constant(c, "route_intercept") * sim::kRadiansPerDegree;
    d.route_cut = fm::constant(c, "route_cut") * sim::kMetresPerNauticalMile;
    d.route_roll = fm::constant(c, "route_roll");
    d.circle_bank = fm::constant(c, "circle_bank") * sim::kRadiansPerDegree;
    FollowData& f = d.follow;
    f.reaction = fm::constant(c, "follow_reaction");
    f.time = fm::constant(c, "follow_time");
    f.brake = fm::constant(c, "follow_brake") * fm::kG0;
    f.brake_at = fm::constant(c, "follow_brake_at") * sim::kMetresPerSecondPerKnot;
    f.turn = fm::constant(c, "follow_turn") * fm::kG0;
    f.closure = fm::constant(c, "follow_closure") * sim::kMetresPerSecondPerKnot;
    f.match = fm::constant(c, "follow_match");
    f.near = fm::constant(c, "follow_near") * sim::kMetresPerFoot;
    f.far = fm::constant(c, "follow_far") * sim::kMetresPerFoot;
    f.slower = fm::constant(c, "follow_slower") * sim::kMetresPerSecondPerKnot;
    f.cross_from = fm::constant(c, "follow_cross_from") * sim::kRadiansPerDegree;
    f.cross_to = fm::constant(c, "follow_cross_to") * sim::kRadiansPerDegree;
    f.over = fm::constant(c, "follow_over");
    f.calm = fm::constant(c, "follow_calm");
    f.load = fm::constant(c, "follow_load");
    f.reserve = fm::constant(c, "follow_reserve");
    f.burner = fm::constant(c, "follow_burner");
    f.lead_time = fm::constant(c, "follow_lead_time");
    f.catch_up = fm::constant(c, "follow_catch_up");
    f.climb_ahead = fm::constant(c, "follow_climb_ahead");
    f.load_by_speed = fm::constant(c, "follow_load_by_speed");
    f.load_least = fm::constant(c, "follow_load_least");
    f.load_share = fm::constant(c, "follow_load_share");
    f.in_place = fm::constant(c, "follow_in_place");
    f.burner_until = fm::constant(c, "follow_burner_until");
    d.traffic = TrafficData::load(c);
    d.runway = RunwayData::load(c);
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
    world.ecs().register_component<Following>();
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
    const world::Runway* const runway = world::runway_of(world.ecs());
    const bool on_ground = !(spawn.altitude > 0.0);
    if (on_ground && runway == nullptr) {
        VIPER_LOG_ERROR("ai", "an AI pilot on the ground needs a runway in the world");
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
    p.slot_tick = pilots % kThinkTicks;
    p.track = now.track;
    p.altitude = now.altitude;
    p.speed = now.speed;
    p.held_throttle = ecs.get<flight::Manoeuvre>(jet).throttle;
    p.data = data_.fingerprint;
    if (on_ground) {
        p.task = Task::TakeOff;
        p.side = world::RunwayLine{*runway}.where(ecs.get<world::Kinematics>(jet).ecef).across;
    }
    ecs.add<Pilot>(jet, p);
    return jet;
}

void Pilots::fly_route(sim::World& world, sim::Entity jet, const mission::Route& route, int number,
                       double side) const {
    if (route.empty()) {
        return;
    }
    avionics::Navigation::load(world, world.ecs().sim_id(jet), route, number);
    begin_route(world.ecs().get<Pilot>(jet), world.ecs().get<world::Kinematics>(jet), side,
                flight_.environment());
}

void Pilots::give_route(sim::World& world, sim::Entity jet, const mission::Route& route,
                        int number) {
    avionics::Navigation::load(world, world.ecs().sim_id(jet), route, number);
}

void Pilots::follow(sim::World& world, sim::Entity jet, sim::SimId lead, const Slot& slot,
                    int number) const {
    Following f;
    f.lead = lead;
    f.slot = slot;
    world.ecs().add<Following>(jet, f);
    Pilot& p = world.ecs().get<Pilot>(jet);
    p.number = number;
    if (p.task != Task::TakeOff) {
        p.task = Task::Follow;
    }
}

void Pilots::land(sim::World& world, sim::Entity jet) {
    if (world::runway_of(world.ecs()) != nullptr) {
        begin_landing(world.ecs().get<Pilot>(jet));
    }
}

void Pilots::think(sim::World& world) const {
    const world::Environment& env = flight_.environment();
    sim::Ecs& ecs = world.ecs();
    const auto slot_tick = static_cast<std::uint32_t>(world.tick() % kThinkTicks);
    std::vector<sim::Entity> due;
    ecs.each<Pilot>([&](sim::Entity e, const Pilot& p) {
        if (p.slot_tick == slot_tick && flight_.jet(ecs.sim_id(e)) != nullptr) {
            due.push_back(e);
        }
    });
    if (due.empty()) {
        return;
    }
    const std::vector<std::pair<sim::Entity, Motion>> aircraft = aircraft_of(ecs);
    const world::Runway* const runway = world::runway_of(ecs);
    std::optional<Field> field;
    if (runway != nullptr) {
        field.emplace(*runway, env);
    }
    std::vector<Motion> others;
    for (const sim::Entity e : due) {
        const sim::SimId id = ecs.sim_id(e);
        Pilot& p = ecs.get<Pilot>(e);
        flight::Manoeuvre& m = ecs.get<flight::Manoeuvre>(e);
        const world::Kinematics& k = ecs.get<world::Kinematics>(e);
        const fm::FlightData air = flight_.jet(id)->flight_data(env.atmosphere());
        const Flying now = flying_of(k, air, env, data_);
        Following* const f = ecs.has<Following>(e) ? &ecs.get<Following>(e) : nullptr;
        others.clear();
        for (const auto& [other, motion] : aircraft) {
            if (other != e) {
                others.push_back(motion);
            }
        }

        if (field && p.task == Task::TakeOff) {
            const sim::Entity first = one_before(ecs, p, f);
            const Motion before =
                first.is_null() ? Motion{} : motion_of(ecs.get<world::Kinematics>(first));
            if (take_off(p, m, k, air, *field, first.is_null() ? nullptr : &before, data_.runway)) {
                continue;
            }
            p.task = Task::Follow;
            m.way = flight::Way::Lift;
        }
        if (p.task == Task::Follow && f == nullptr) {
            go_on_alone(world, id, {}, p, k, now, env);
        }
        if (field && f != nullptr) {
            land_as_lead_does(ecs, *f, p, m, k, *field, data_.runway);
        }
        if (p.task == Task::Follow) {
            const world::Kinematics* lead = lead_of(ecs, *f, env);
            if (lead == nullptr && follow_next(ecs, *f)) {
                lead = lead_of(ecs, *f, env);
            }
            if (lead != nullptr) {
                look_at_lead(*f, *lead);
                ai::follow(*f, p, m, k, now, env, data_);
            } else {
                go_on_alone(world, id, *f, p, k, now, env);
            }
        }
        if (p.task == Task::Route && field &&
            comes_home(*avionics::Navigation::of(world, id), *field, k.ecef, data_.runway)) {
            begin_landing(p);
        }
        if (p.task == Task::Land && field) {
            const std::optional<Circling> waits = ai::land(
                p, m, k, now, air, *field, others, waiting_before(ecs, id, p.number), data_);
            if (!waits) {
                continue;
            }
            Course c = circle(waits->centre, waits->radius, waits->altitude, k, now,
                              level_speed(k, now), data_);
            c.slow = (waits->speed - now.calibrated) * now.speed / std::max(now.calibrated, 1.0);
            fly(c, p, m, k, now, env, data_);
        } else if (p.task == Task::Route) {
            fly(route(p, *avionics::Navigation::of(world, id), k, now, data_), p, m, k, now, env,
                data_);
        } else if (p.task == Task::Hold) {
            fly(hold(p, now, data_), p, m, k, now, env, data_);
        }
        (void)keep_apart(m, motion_of(k), others, now.up, data_.traffic);
        p.recovering = keep_clear(p.recovering, m, k, air, env, data_.ground);
    }
}

}  // namespace viper::ai
