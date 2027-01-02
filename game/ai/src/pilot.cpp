#include "flying.hpp"
#include "runway.hpp"
#include "senses.hpp"

#include <viper/ai/leg.hpp>
#include <viper/ai/pilot.hpp>
#include <viper/ai/radio.hpp>
#include <viper/ai/steer.hpp>
#include <viper/avionics/navigation.hpp>
#include <viper/core/dmath.hpp>
#include <viper/core/log.hpp>
#include <viper/flight/manoeuvre.hpp>
#include <viper/fm/table.hpp>
#include <viper/sim/geo.hpp>
#include <viper/sim/tick.hpp>
#include <viper/sim/track.hpp>
#include <viper/sim/units.hpp>
#include <viper/world/components.hpp>

#include <algorithm>
#include <array>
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

// Null when there is nobody to follow.
const Contact* lead_in(const Known& known, const Following& f) {
    const Contact* const lead = known.find(f.lead);
    return lead != nullptr && !lead->out && !known.is_down(f.lead) ? lead : nullptr;
}

// An AI lead says so; the player lowers the gear near the runway.
bool lead_lands(const Said& said, const sim::Vec3& ecef, const Following& f, const Field& field,
                const RunwayData& d) {
    const world::OnRunway at = field.line.where(ecef);
    return said.lands ||
           (f.gear_was_up && said.gear_down && level_size(at.along, at.across) < d.leave &&
            field.height(ecef) < d.leave_height);
}

void begin_landing(Pilot& p) {
    p.task = Task::Land;
    p.phase = RunwayPhase::Circle;
}

// Leaves a lead who lands, and comes back if they change their mind, unless it is too late for
// that.
void land_as_lead_does(const Known& known, Following& f, Pilot& p, flight::Manoeuvre& m,
                       const world::Kinematics& k, const Field& field, const RunwayData& d) {
    const Contact* const lead = known.find(f.lead);
    const Said* const said = known.said_by(f.lead);
    if (lead == nullptr || said == nullptr) {
        return;
    }
    f.gear_was_up = f.gear_was_up || !said->gear_down;
    const bool lands = lead_lands(*said, lead->motion.ecef, f, field, d);
    const bool may_return = p.phase < RunwayPhase::Flare && field.height(k.ecef) > d.decide;
    if (p.task == Task::Follow && lands) {
        begin_landing(p);
    } else if (p.task == Task::Land && !lands && !lead->out && may_return) {
        p.task = Task::Follow;
        f.seen = 0;  // what they saw before is long past
        m.way = flight::Way::Lift;
        m.gear_down = false;
    }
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

// The steerpoint to go on to from here: the end of the leg that is the shortest way to join,
// turning included.
std::uint8_t next_from_here(const avionics::NavigationState& nav, const world::Kinematics& k,
                            const Flying& now, const PilotData& d) {
    const double speed = level_speed(k, now);
    const double radius = speed * speed / side_of(d.bank);
    std::uint8_t best = 0;
    double shortest = 0.0;
    for (std::uint8_t i = 1; i < nav.count; ++i) {
        const OnLeg at = on_leg(k.ecef, end_of(nav, i - 1U).place, end_of(nav, i).place);
        const double before = std::max(at.left - at.length, 0.0);
        const double past = std::max(-at.left, 0.0);
        const double way = level_size(at.across, before + past) +
                           radius * std::abs(dm::wrap_pi(at.course - now.track));
        if (i == 1 || way < shortest) {
            shortest = way;
            best = i == 1 && before > 0.0 ? 0 : i;  // the first one is still ahead
        }
    }
    return best;
}

// The steerpoint that somebody who led the flight has named last, if the own route has it.
std::optional<std::uint8_t> told_steerpoint(const Known& known,
                                            const avionics::NavigationState& nav) {
    const Heard* last = nullptr;
    for (const Heard& h : known.flight) {
        if (h.said.steerpoint > 0 && (last == nullptr || h.tick > last->tick)) {
            last = &h;
        }
    }
    if (last == nullptr || last->said.steerpoint > nav.count) {
        return std::nullopt;
    }
    const auto i = static_cast<std::uint8_t>(last->said.steerpoint - 1);
    const Place& place = last->said.place;
    const bool same = nav.lat_deg[i] == place.lat_deg && nav.lon_deg[i] == place.lon_deg;
    return same ? std::optional{i} : std::nullopt;
}

// One pilot and one decision.
struct Moment {
    sim::World& world;
    const world::Environment& env;
    const Field* field;  // null without a runway
    const PilotData& data;
    Pilot& p;
    Following* f;                    // null without a lead
    avionics::NavigationState* nav;  // null without a route
    flight::Manoeuvre& m;
    const world::Kinematics& k;
    const fm::FlightData& air;
    const Flying& now;
    const Known& known;
};

void call(const Moment& t, Word word, int whom = 0) {
    Call c;
    c.tick = t.world.tick();
    c.number = t.p.number;
    c.word = word;
    c.whom = whom;
    say(t.world.ecs(), c);
}

// Somebody else to follow when the lead is gone. False: it is they who lead now. All of it was
// briefed, so that nobody has to ask.
bool next_lead(const Moment& t) {
    // The place of the lead, if he followed somebody himself.
    const sim::Ecs& ecs = t.world.ecs();
    const sim::Entity lead = ecs.find(t.f->lead);
    if (!lead.is_null() && ecs.has<Following>(lead)) {
        const Following& his = ecs.get<Following>(lead);
        const Following in_his_place{.lead = his.lead, .slot = his.slot};
        if (lead_in(t.known, in_his_place) != nullptr) {
            *t.f = in_his_place;
            return true;
        }
    }
    // Number 1 is gone. Number 3 led the other element; the others keep their places.
    for (const int number : {3, 2, 4}) {
        if (number == t.p.number) {
            return false;
        }
        if (const Contact* const mate = t.known.mate(number)) {
            *t.f = {.lead = mate->who, .slot = t.f->slot};
            return true;
        }
    }
    return false;
}

// Without a lead: on with the route, or straight on.
void lead_on(const Moment& t) {
    const bool followed = std::ranges::any_of(
        std::array{2, 3, 4}, [&](int number) { return t.known.mate(number) != nullptr; });
    if (t.f != nullptr && followed) {
        call(t, Word::Lead);
    }
    if (t.nav == nullptr) {
        t.p.task = Task::Hold;
        t.p.track = t.now.track;
        t.p.altitude = t.now.altitude;
        t.p.speed = t.now.speed;
        return;
    }
    t.nav->selected =
        told_steerpoint(t.known, *t.nav).value_or(next_from_here(*t.nav, t.k, t.now, t.data));
    begin_route(t.p, t.k, 0.0, t.env);
}

// What has changed: the lead is gone or lands, or the route ends at home.
void change_task(const Moment& t) {
    Pilot& p = t.p;
    if (t.field != nullptr && t.f != nullptr) {
        land_as_lead_does(t.known, *t.f, p, t.m, t.k, *t.field, t.data.runway);
    }
    if (p.task == Task::Follow) {
        const bool led = t.f != nullptr && (lead_in(t.known, *t.f) != nullptr || next_lead(t));
        if (!led) {
            lead_on(t);
        }
    }
    if (p.task == Task::Route && t.field != nullptr &&
        comes_home(*t.nav, *t.field, t.k.ecef, t.data.runway)) {
        begin_landing(p);
    }
}

void follow_lead(const Moment& t) {
    const Contact& lead = *lead_in(t.known, *t.f);
    const bool was_blind = t.f->blind;
    look_at_lead(*t.f, lead, t.data.follow);
    if (t.f->blind != was_blind) {
        call(t, t.f->blind ? Word::Blind : Word::Visual);
    }
    const Said* const said = t.known.said_by(t.f->lead);
    follow(*t.f, lead, said != nullptr ? said->number : 1, t.p, t.m, t.k, t.now, t.env, t.data);
}

// False on the runway, the final and the way out: there the rules for the ground and for other
// aircraft have no say.
bool fly_to_land(const Moment& t) {
    const std::optional<Circling> waits =
        land(t.p, t.m, t.k, t.now, t.air, *t.field, t.known.near_field, t.known.waiting, t.data);
    if (!waits) {
        return false;
    }
    Course c = circle(waits->centre, waits->radius, waits->altitude, t.k, t.now,
                      level_speed(t.k, t.now), t.data);
    c.slow = (waits->speed - t.now.calibrated) * t.now.speed / std::max(t.now.calibrated, 1.0);
    fly(c, t.p, t.m, t.k, t.now, t.env, t.data);
    return true;
}

// A call for each enemy just noticed, unless the flight has heard of them already.
void call_tally(const Moment& t) {
    constexpr sim::Tick kStillKnown = sim::Tick{30} * sim::kBaseRateHz;
    const sim::Tick tick = t.world.tick();
    for (const Contact& c : t.known.aircraft) {
        if (!c.just_noticed || !c.enemy || c.out) {
            continue;
        }
        const std::vector<Call> calls =
            calls_since(t.world.ecs(), tick > kStillKnown ? tick - kStillKnown : 0);
        if (std::ranges::any_of(calls, [&](const Call& call) {
                return call.word == Word::Tally && call.about == c.who;
            })) {
            continue;
        }
        const sim::Vec3 away = c.motion.ecef - t.k.ecef;
        const double bearing =
            dm::wrap_pi(dm::atan2(sim::dot(away, t.now.ned.east), sim::dot(away, t.now.ned.north)) -
                        t.now.track);
        const int hour = static_cast<int>(std::floor(bearing / (dm::kHalfPi / 3.0) + 0.5));
        const double miles = sim::norm(away) / sim::kMetresPerNauticalMile;
        say(t.world.ecs(), {.tick = tick,
                            .number = t.p.number,
                            .word = Word::Tally,
                            .about = c.who,
                            .clock = hour > 0 ? hour : hour + 12,
                            .miles = std::max(static_cast<int>(std::floor(miles + 0.5)), 1)});
    }
}

void decide(const Moment& t) {
    Pilot& p = t.p;
    if (t.f != nullptr) {
        call_tally(t);
    }
    for (std::size_t i = 0; i < t.known.found_down.size(); ++i) {
        if (t.known.found_down[i]) {
            call(t, Word::Down, static_cast<int>(i) + 1);
        }
    }
    if (p.task == Task::TakeOff && t.field != nullptr) {
        if (take_off(p, t.m, t.k, t.air, *t.field, t.known.before, t.data.runway)) {
            return;
        }
        p.task = Task::Follow;
        t.m.way = flight::Way::Lift;
    }
    change_task(t);
    switch (p.task) {
        case Task::Follow: follow_lead(t); break;
        case Task::Route:
            fly(route(p, *t.nav, t.k, t.now, t.data), p, t.m, t.k, t.now, t.env, t.data);
            break;
        case Task::Hold: fly(hold(p, t.now, t.data), p, t.m, t.k, t.now, t.env, t.data); break;
        case Task::Land:
            if (t.field != nullptr && !fly_to_land(t)) {
                return;
            }
            break;
        case Task::TakeOff: break;
    }
    std::vector<Motion> others;
    others.reserve(t.known.aircraft.size());
    for (const Contact& c : t.known.aircraft) {
        others.push_back(c.motion);
    }
    (void)keep_apart(t.m, motion_of(t.k), others, t.now.up, t.data.traffic);
    p.recovering = keep_clear(p.recovering, t.m, t.k, t.air, t.env, t.data.ground);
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
    d.throttle = {.gain = fm::constant(c, "fly_throttle_gain"),
                  .integral = fm::constant(c, "fly_throttle_integral"),
                  .damping = fm::constant(c, "fly_throttle_damping")};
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
    f.blind_after = fm::constant(c, "follow_blind_after");
    f.visual_after = fm::constant(c, "follow_visual_after");
    f.blind_trail = fm::constant(c, "follow_blind_trail") * sim::kMetresPerNauticalMile;
    f.blind_above = fm::constant(c, "follow_blind_above") * sim::kMetresPerFoot;
    f.blind_time = fm::constant(c, "follow_blind_time");
    f.blind_closure = fm::constant(c, "follow_blind_closure") * sim::kMetresPerSecondPerKnot;
    d.senses = SensesData::load(c);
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
    world.ecs().register_component<Senses>();
    world.ecs().register_component<Radio>();
    sim::register_tracks(world.ecs());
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
    if (ecs.entities(sim::mask_of<Radio>()).empty()) {
        (void)ecs.create<Radio>();
    }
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
        p.lane = world::RunwayLine{*runway}.where(ecs.get<world::Kinematics>(jet).ecef).across;
    }
    ecs.add<Pilot>(jet, p);
    Senses senses;
    senses.notice = world.make_stream(ecs.sim_id(jet).value, world::rng::kPurposeNotice);
    ecs.add<Senses>(jet, senses);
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
        const bool dead = ecs.has<world::Health>(e) && ecs.get<world::Health>(e).dead != 0;
        if (!dead && p.slot_tick == slot_tick && flight_.jet(ecs.sim_id(e)) != nullptr) {
            due.push_back(e);
        }
    });
    if (due.empty()) {
        return;
    }
    const world::Runway* const runway = world::runway_of(ecs);
    std::optional<Field> field;
    if (runway != nullptr) {
        field.emplace(*runway, env);
    }
    for (const sim::Entity e : due) {
        const sim::SimId id = ecs.sim_id(e);
        const world::Kinematics& k = ecs.get<world::Kinematics>(e);
        const fm::FlightData air = flight_.jet(id)->flight_data(env.atmosphere());
        const Field* const runway_here = field ? &*field : nullptr;
        decide({.world = world,
                .env = env,
                .field = runway_here,
                .data = data_,
                .p = ecs.get<Pilot>(e),
                .f = ecs.has<Following>(e) ? &ecs.get<Following>(e) : nullptr,
                .nav = avionics::Navigation::of(world, id),
                .m = ecs.get<flight::Manoeuvre>(e),
                .k = k,
                .air = air,
                .now = flying_of(k, air, env, data_),
                .known = look_around(world, e, env, runway_here, data_)});
    }
}

}  // namespace viper::ai
