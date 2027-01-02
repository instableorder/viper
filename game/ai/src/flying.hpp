// What the tasks of an AI pilot share: where the jet is, the ground ahead, the throttle.
#pragma once

#include <viper/ai/pilot.hpp>
#include <viper/flight/manoeuvre.hpp>
#include <viper/fm/f16.hpp>
#include <viper/sim/geo.hpp>
#include <viper/sim/tick.hpp>
#include <viper/sim/vec.hpp>
#include <viper/world/components.hpp>
#include <viper/world/environment.hpp>

#include <cstddef>
#include <cstdint>

namespace viper::ai {

// Each pilot decides at the rate of the Tactical group, but on a tick of its own: a decision over
// terrain takes ten times as long as flying a tick.
constexpr std::uint32_t kThinkTicks =
    sim::kGroupDivisor[static_cast<std::size_t>(sim::RateGroup::Tactical)];
constexpr double kThinkSeconds = sim::kTickSeconds * kThinkTicks;

// Where a jet is and how it moves, as its own instruments would say.
struct Flying {
    sim::geo::NedFrame ned;
    sim::Vec3 up;
    double altitude = 0.0;     // m above mean sea level
    double track = 0.0;        // rad true, over the ground
    sim::Vec3 path{};          // where it flies, unit, ECEF
    double path_speed = 0.0;   // m/s along it, relative to the Earth
    double speed = 0.0;        // m/s, true airspeed
    double calibrated = 0.0;   // m/s, airspeed
    double most_load = 0.0;    // g it could pull now
    double speeding_up = 0.0;  // m/s^2
};

[[nodiscard]] Flying flying_of(const world::Kinematics& k, const fm::FlightData& air,
                               const world::Environment& env, const PilotData& d);

[[nodiscard]] double level_size(double north, double east);

// m/s over the ground, at least 1.
[[nodiscard]] double level_speed(const world::Kinematics& k, const Flying& now);

// m/s^2 across the flight path in a level turn with this bank.
[[nodiscard]] double side_of(double bank);

// The climb, m/s, that the ground ahead asks for on the way to the track `wanted`, which itself
// turns by `side` (m/s^2, right is positive): straight over what is higher than the jet, and down
// to what is lower so that it can still level off.
[[nodiscard]] double climb_for_ground(double wanted, double side, const world::Kinematics& k,
                                      const Flying& now, const world::Environment& env,
                                      const PilotData& d);

// Throttle and speed brake for a jet `slow` m/s too slow that speeds up by `speeding_up` m/s^2 more
// than it should. The brake comes out when it is `brake_at` m/s too fast.
void set_throttle(flight::Manoeuvre& m, Pilot& p, double slow, double speeding_up, double brake_at,
                  const ThrottleData& d);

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
         const Flying& now, const world::Environment& env, const PilotData& d);

// Task::Follow (formation.cpp): first a look at the lead, once for each decision.
void look_at_lead(Following& f, const Contact& lead, const FollowData& d);
void follow(const Following& f, const Contact& lead, int lead_number, Pilot& p,
            flight::Manoeuvre& m, const world::Kinematics& k, const Flying& now,
            const world::Environment& env, const PilotData& data);

}  // namespace viper::ai
