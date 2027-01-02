#include "senses.hpp"

#include <viper/avionics/navigation.hpp>
#include <viper/core/dmath.hpp>
#include <viper/flight/flight.hpp>
#include <viper/fm/table.hpp>
#include <viper/sim/tick.hpp>
#include <viper/sim/track.hpp>
#include <viper/sim/units.hpp>
#include <viper/world/components.hpp>

#include <algorithm>
#include <cmath>

namespace viper::ai {

namespace dm = core::dm;

namespace {

bool dead(const sim::Ecs& ecs, sim::Entity e) {
    return ecs.has<world::Health>(e) && ecs.get<world::Health>(e).dead != 0;
}

// Whom a pilot follows in the end: the same for all of a flight.
sim::SimId first_of_flight(const sim::Ecs& ecs, sim::SimId id) {
    for (int i = 0; i < kMostInFlight; ++i) {
        const sim::Entity e = ecs.find(id);
        if (e.is_null() || !ecs.has<Following>(e)) {
            break;
        }
        id = ecs.get<Following>(e).lead;
    }
    return id;
}

// 0 in the dark to 1.
double daylight_at(const sim::Vec3& ecef, const sim::World& world, const world::Environment& env,
                   const SensesData& d) {
    const double sun = dm::asin(-sim::dot(env.sun_direction(world), env.down(ecef)));
    return std::clamp(1.0 + sun / d.dusk, 0.0, 1.0);
}

bool in_sight(const world::Kinematics& me, const world::Kinematics& other, double size,
              bool friendly, bool noticed, double daylight, const world::Environment& env,
              const SensesData& d) {
    const sim::Vec3 away = other.ecef - me.ecef;
    const double distance = std::max(sim::norm(away), 1.0);
    const sim::Vec3 there = away / distance;
    const sim::Vec3 nose = sim::rotate(other.attitude, {1.0, 0.0, 0.0});
    const double aspect = dm::acos(std::clamp(-sim::dot(nose, there), -1.0, 1.0));
    const double most =
        seen_from(size, aspect, friendly, daylight, d) * (noticed ? d.watched : 1.0);
    return distance < most &&
           (friendly || !behind_own_jet(sim::rotate(sim::conjugate(me.attitude), there), d)) &&
           env.line_of_sight(me.ecef, other.ecef);
}

// Somebody far from the nose, or nearly too far away, takes longer.
bool notices(Senses& senses, const world::Kinematics& me, const world::Kinematics& other,
             const SensesData& d) {
    const sim::Vec3 away = other.ecef - me.ecef;
    const double distance = sim::norm(away);
    const sim::Vec3 nose = sim::rotate(me.attitude, {1.0, 0.0, 0.0});
    const double ahead = sim::dot(nose, away) / std::max(distance, 1.0);
    const double near = 1.0 - std::min(distance / d.side, 0.9);
    const double seconds = d.notice * (2.0 - ahead) / near;
    return senses.notice.next_double(0.0, 1.0) < kThinkSeconds / seconds;
}

// The tracks of one jet, at hand while it looks around.
class TrackTable {
public:
    TrackTable(sim::World& world, sim::SimId platform, Senses& senses)
        : ecs_(world.ecs()), platform_(platform), now_(world.tick()), senses_(senses) {}

    // First: drops what is older than this, and finds the rest.
    void open(double oldest) {
        for (const sim::SensorKind sensor : {sim::SensorKind::Visual, sim::SensorKind::Datalink}) {
            sim::drop_tracks(ecs_, platform_, sensor,
                             [&](const sim::Track& t) { return age(t) > oldest; });
        }
        ecs_.each<sim::Track>([&](sim::Entity e, const sim::Track& t) {
            if (t.platform == platform_) {
                tracks_.push_back(e);
            }
        });
    }

    [[nodiscard]] sim::Track* find(sim::SensorKind sensor, sim::SimId who) const {
        for (const sim::Entity e : tracks_) {
            sim::Track& t = ecs_.get<sim::Track>(e);
            if (t.sensor == sensor && t.truth == who) {
                return &t;
            }
        }
        return nullptr;
    }

    void write(sim::SensorKind sensor, sim::SimId who, const world::Kinematics& k) {
        sim::Track* t = find(sensor, who);
        if (t == nullptr) {
            sim::Track made;
            made.id = senses_.next_track++;
            made.platform = platform_;
            made.sensor = sensor;
            made.truth = who;
            tracks_.push_back(sim::create_track(ecs_, made));
            t = &ecs_.get<sim::Track>(tracks_.back());
        }
        t->state = sim::TrackState::Firm;
        t->last_seen = now_;
        t->ecef = k.ecef;
        t->velocity = k.velocity;
        t->has_velocity = true;
    }

    [[nodiscard]] double age(const sim::Track& t) const { return sim::seconds(now_ - t.last_seen); }

private:
    sim::Ecs& ecs_;
    sim::SimId platform_;
    sim::Tick now_;
    Senses& senses_;
    std::vector<sim::Entity> tracks_;
};

// Looks for one aircraft and hears of it. Nothing if it is not known.
std::optional<Contact> sense(const sim::Ecs& ecs, sim::Entity jet, sim::Entity other,
                             Senses& senses, TrackTable& tracks, double daylight,
                             const world::Environment& env, const SensesData& d) {
    using sim::SensorKind;
    constexpr double kStanding = 30.0;  // m/s
    const sim::SimId who = ecs.sim_id(other);
    const world::Kinematics& me = ecs.get<world::Kinematics>(jet);
    const world::Kinematics& k = ecs.get<world::Kinematics>(other);
    const bool friendly = first_of_flight(ecs, ecs.sim_id(jet)) == first_of_flight(ecs, who);
    const bool lives = !dead(ecs, other);

    const bool noticed = tracks.find(SensorKind::Visual, who) != nullptr;
    const bool seen = in_sight(me, k, ecs.get<world::Signature>(other).size, friendly, noticed,
                               daylight, env, d) &&
                      (noticed || friendly || notices(senses, me, k, d));
    if (seen) {
        tracks.write(SensorKind::Visual, who, k);
    }
    if (friendly && lives) {
        const sim::Track* const report = tracks.find(SensorKind::Datalink, who);
        if (report == nullptr || tracks.age(*report) > d.datalink - 0.5 * kThinkSeconds) {
            tracks.write(SensorKind::Datalink, who, k);
        }
    }

    Contact c;
    c.who = who;
    c.seen = seen;
    c.just_noticed = seen && !noticed;
    c.enemy = ecs.get<world::Signature>(other).side != ecs.get<world::Signature>(jet).side;
    c.friendly = friendly;
    if (seen) {
        c.motion = motion_of(k);
    } else {
        const sim::Track* const visual = tracks.find(SensorKind::Visual, who);
        const sim::Track* const report = tracks.find(SensorKind::Datalink, who);
        const sim::Track* const last =
            visual == nullptr || (report != nullptr && report->last_seen > visual->last_seen)
                ? report
                : visual;
        if (last == nullptr) {
            return std::nullopt;
        }
        c.motion = {.ecef = last->ecef + last->velocity * tracks.age(*last),
                    .velocity = last->velocity};
    }
    const bool stands = sim::norm(c.motion.velocity) < kStanding && on_ground(env, c.motion.ecef);
    c.dead = seen && !lives;
    c.out = stands || c.dead;
    return c;
}

// What somebody would say now.
Said words_of(sim::World& world, sim::Entity speaker) {
    const sim::Ecs& ecs = world.ecs();
    Said said;
    bool leads = true;
    if (ecs.has<Pilot>(speaker)) {
        const Pilot& p = ecs.get<Pilot>(speaker);
        said.number = p.number;
        said.lands = p.task == Task::Land;
        said.down = ecs.get<Senses>(speaker).down;
        leads = p.task == Task::Route;
    } else if (ecs.has<flight::PilotControls>(speaker)) {
        said.gear_down = ecs.get<flight::PilotControls>(speaker).gear_down;
    }
    const avionics::NavigationState* const nav =
        avionics::Navigation::of(world, ecs.sim_id(speaker));
    if (leads && nav != nullptr && nav->count > 0) {
        said.steerpoint = nav->selected + 1;
        said.place = {nav->lat_deg[nav->selected], nav->lon_deg[nav->selected]};
    }
    return said;
}

void listen(sim::World& world, sim::Entity jet, sim::Entity other, Senses& senses) {
    const sim::Ecs& ecs = world.ecs();
    const sim::SimId from = ecs.sim_id(other);
    if (dead(ecs, other) || first_of_flight(ecs, ecs.sim_id(jet)) != first_of_flight(ecs, from)) {
        return;
    }
    // Where they were heard before, else the place of whom one has not heard for the longest time.
    auto heard = std::ranges::find(senses.heard, from, &Heard::from);
    if (heard == senses.heard.end()) {
        heard = std::ranges::min_element(senses.heard, {}, &Heard::tick);
    }
    *heard = {.from = from, .tick = world.tick(), .said = words_of(world, other)};
    for (std::size_t i = 0; i < senses.down.size(); ++i) {
        senses.down[i] = senses.down[i] || heard->said.down[i];
    }
}

// Whom of the flight they see dead or hear no more.
Downed find_down(const Known& known, Senses& senses) {
    Downed found{};
    for (const Heard& h : senses.heard) {
        const auto i = static_cast<std::size_t>(h.said.number - 1);
        if (!h.from.valid() || i >= found.size() || senses.down[i]) {
            continue;
        }
        const Contact* const contact = known.find(h.from);
        found[i] = contact == nullptr || contact->dead;
        senses.down[i] = found[i];
    }
    return found;
}

// Those who wait to land and come before this one.
int waiting_before(const sim::Ecs& ecs, sim::SimId id, int number) {
    int waiting = 0;
    ecs.each<Pilot>([&](sim::Entity e, const Pilot& p) {
        const bool before = p.number < number || (p.number == number && ecs.sim_id(e) < id);
        const bool waits = p.phase == RunwayPhase::Circle || p.phase == RunwayPhase::ClimbOut;
        waiting += p.task == Task::Land && waits && before && !dead(ecs, e) ? 1 : 0;
    });
    return waiting;
}

// Who takes off before this one: the next lower number that is still there, or the lead.
sim::Entity one_before(const sim::Ecs& ecs, sim::Entity jet) {
    const int number = ecs.get<Pilot>(jet).number;
    sim::Entity found{};
    int highest = 1;
    ecs.each<Pilot>([&](sim::Entity e, const Pilot& other) {
        if (!dead(ecs, e) && other.number < number && other.number > highest) {
            highest = other.number;
            found = e;
        }
    });
    const bool has_lead = found.is_null() && ecs.has<Following>(jet);
    return has_lead ? ecs.find(ecs.get<Following>(jet).lead) : found;
}

void ask_tower(Known& known, const sim::Ecs& ecs, sim::Entity jet, const Field& field,
               const PilotData& d) {
    const Pilot& p = ecs.get<Pilot>(jet);
    if (p.task == Task::TakeOff) {
        const sim::Entity before = one_before(ecs, jet);
        if (!before.is_null()) {
            known.before = motion_of(ecs.get<world::Kinematics>(before));
        }
    }
    known.waiting = waiting_before(ecs, ecs.sim_id(jet), p.number);
    ecs.each<world::Kinematics, world::Signature>(
        [&](sim::Entity e, const world::Kinematics& k, const world::Signature& s) {
            const world::OnRunway at = field.line.where(k.ecef);
            if (e != jet && s.category == world::category::kAir &&
                level_size(at.along, at.across) < 2.0 * d.runway.circle_back) {
                known.near_field.push_back(motion_of(k));
            }
        });
}

}  // namespace

const Contact* Known::find(sim::SimId who) const noexcept {
    const auto it = std::ranges::find(aircraft, who, &Contact::who);
    return it != aircraft.end() ? &*it : nullptr;
}

const Said* Known::said_by(sim::SimId who) const noexcept {
    const auto it = std::ranges::find(flight, who, &Heard::from);
    return it != flight.end() ? &it->said : nullptr;
}

bool Known::is_down(sim::SimId who) const noexcept {
    const Said* const said = said_by(who);
    const auto i = said != nullptr ? static_cast<std::size_t>(said->number - 1) : down.size();
    return i < down.size() && down[i];
}

const Contact* Known::mate(int number) const noexcept {
    const auto it = std::ranges::find_if(
        flight, [&](const Heard& h) { return h.from.valid() && h.said.number == number; });
    if (it == flight.end() || is_down(it->from)) {
        return nullptr;
    }
    const Contact* const contact = find(it->from);
    return contact != nullptr && !contact->out ? contact : nullptr;
}

SensesData SensesData::load(const std::map<std::string, double>& pilot) {
    const auto get = [&pilot](const char* key) { return fm::constant(pilot, key); };
    SensesData d;
    d.side = get("eyes_side") * sim::kMetresPerNauticalMile;
    d.nose = get("eyes_nose") * sim::kMetresPerNauticalMile;
    d.size = get("eyes_size");
    d.watched = get("eyes_watched");
    d.lights = get("eyes_lights") * sim::kMetresPerNauticalMile;
    d.dusk = get("eyes_dusk") * sim::kRadiansPerDegree;
    d.down_nose = get("eyes_down_nose") * sim::kRadiansPerDegree;
    d.down_side = get("eyes_down_side") * sim::kRadiansPerDegree;
    d.down_tail = get("eyes_down_tail") * sim::kRadiansPerDegree;
    d.notice = get("eyes_notice");
    d.remember = get("eyes_remember");
    d.datalink = get("datalink_every");
    return d;
}

double seen_from(double size, double aspect, bool friendly, double daylight,
                 const SensesData& d) noexcept {
    const double by_day = (d.nose + (d.side - d.nose) * dm::sin(aspect)) * size / d.size;
    return std::max(by_day * daylight, friendly ? d.lights : 0.0);
}

bool behind_own_jet(const sim::Vec3& body, const SensesData& d) noexcept {
    const double off_nose = std::abs(dm::atan2(body.y, body.x));
    const double down = dm::asin(std::clamp(body.z, -1.0, 1.0));
    const double lowest =
        off_nose < dm::kHalfPi
            ? d.down_nose + (d.down_side - d.down_nose) * off_nose / dm::kHalfPi
            : d.down_side + (d.down_tail - d.down_side) * (off_nose / dm::kHalfPi - 1.0);
    return down > lowest;
}

Known look_around(sim::World& world, sim::Entity jet, const world::Environment& env,
                  const Field* field, const PilotData& d) {
    sim::Ecs& ecs = world.ecs();
    std::vector<sim::Entity> others;
    ecs.each<world::Kinematics, world::Signature>(
        [&](sim::Entity e, const world::Kinematics&, const world::Signature& s) {
            if (e != jet && s.category == world::category::kAir) {
                others.push_back(e);
            }
        });
    Senses& senses = ecs.get<Senses>(jet);
    TrackTable tracks(world, ecs.sim_id(jet), senses);
    tracks.open(d.senses.remember);
    const double daylight = daylight_at(ecs.get<world::Kinematics>(jet).ecef, world, env, d.senses);

    Known known;
    for (const sim::Entity other : others) {
        listen(world, jet, other, senses);
        if (const std::optional<Contact> c =
                sense(ecs, jet, other, senses, tracks, daylight, env, d.senses)) {
            known.aircraft.push_back(*c);
        }
    }
    known.found_down = find_down(known, senses);
    known.flight = senses.heard;
    known.down = senses.down;
    if (field != nullptr) {
        ask_tower(known, ecs, jet, *field, d);
    }
    return known;
}

}  // namespace viper::ai
