#include "senses.hpp"

#include <viper/flight/flight.hpp>
#include <viper/world/components.hpp>

#include <algorithm>
#include <cmath>

namespace viper::ai {

namespace {

bool dead(const sim::Ecs& ecs, sim::Entity e) {
    return ecs.has<world::Health>(e) && ecs.get<world::Health>(e).dead != 0;
}

Contact contact_of(const sim::Ecs& ecs, sim::Entity e, const world::Environment& env) {
    constexpr double kStanding = 30.0;  // m/s
    const world::Kinematics& k = ecs.get<world::Kinematics>(e);
    const bool stands = sim::norm(k.velocity) < kStanding && on_ground(env, k.ecef);
    Contact c{.who = ecs.sim_id(e), .motion = motion_of(k), .out = stands || dead(ecs, e)};
    if (ecs.has<Pilot>(e)) {
        c.lands = ecs.get<Pilot>(e).task == Task::Land;
    } else if (ecs.has<flight::PilotControls>(e)) {
        c.gear_down = ecs.get<flight::PilotControls>(e).gear_down;
    }
    return c;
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

Known look_around(const sim::Ecs& ecs, sim::Entity jet, const world::Environment& env,
                  const Field* field, const PilotData& d) {
    Known known;
    ecs.each<world::Kinematics, world::Signature>(
        [&](sim::Entity e, const world::Kinematics&, const world::Signature& s) {
            if (e != jet && s.category == world::category::kAir) {
                known.aircraft.push_back(contact_of(ecs, e, env));
            }
        });
    if (field != nullptr) {
        ask_tower(known, ecs, jet, *field, d);
    }
    return known;
}

}  // namespace viper::ai
