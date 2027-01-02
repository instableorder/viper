// AI pilots. Ten times a second each decides where its jet should go, and steer.hpp makes lift and
// load of that. traffic.hpp takes over if another aircraft comes too near, then ground.hpp if the
// ground does. flight::Manoeuvre on the jet's entity takes the result to the stick.
//
// Tasks: hold a track, an altitude and a speed; fly the route in the jet's own navigation computer
// (avionics/navigation.hpp); follow a lead (formation.hpp). They know their own jet, the ground and
// how other aircraft move, for now exactly.
//
// A route is flown straight from steerpoint to steerpoint, in altitude too, with the speed of the
// leg over the ground. Turns begin early enough to roll out on the next leg, but initial point and
// target are flown over first. Over the last steerpoint they circle to the left. Where the ground
// is too high for a task, they go over it (`keep`), long before ground.hpp would take the jet.
#pragma once

#include <viper/ai/formation.hpp>
#include <viper/ai/ground.hpp>
#include <viper/ai/traffic.hpp>
#include <viper/flight/flight.hpp>
#include <viper/mission/route.hpp>
#include <viper/sim/ecs.hpp>
#include <viper/sim/world.hpp>
#include <viper/world/environment.hpp>
#include <viper/world/ids.hpp>

#include <cstdint>
#include <filesystem>
#include <string_view>

namespace viper::ai {

enum class Task : std::uint8_t { Hold = 0, Route = 1, Follow = 2 };

// On the jet's entity, beside its flight::Manoeuvre.
struct Pilot {
    static constexpr sim::ComponentId kComponentId = world::component::kPilot;
    static constexpr std::string_view kComponentName = "ai.Pilot";
    static constexpr sim::Persistence kPersistence = sim::Persistence::Saved;
    static constexpr std::uint32_t kVersion = 2;  // 2: recovering, Task::Route

    Task task = Task::Hold;
    // Task::Hold
    double track = 0.0;     // rad true, over the ground
    double altitude = 0.0;  // m above mean sea level
    double speed = 0.0;     // m/s, true airspeed
    // Task::Route: where the way to the first steerpoint begins, and how far to the right of the
    // route to fly.
    double begin_lat_deg = 0.0;
    double begin_lon_deg = 0.0;
    double begin_altitude = 0.0;  // m above mean sea level
    double side = 0.0;            // m
    bool arrived = false;         // at the last steerpoint: circling
    // Any task
    double held_throttle = 0.0;   // what holds the speed, found while flying
    bool recovering = false;      // ground.hpp has the jet
    std::uint32_t slot_tick = 0;  // on which tick of a tenth of a second it decides
    std::uint64_t data = 0;       // PilotData::fingerprint it flies with

    template <typename S, typename V>
    static void fields(S& s, V&& v) {
        v("task", s.task);
        v("track", s.track);
        v("altitude", s.altitude);
        v("speed", s.speed);
        v("begin_lat_deg", s.begin_lat_deg);
        v("begin_lon_deg", s.begin_lon_deg);
        v("begin_altitude", s.begin_altitude);
        v("side", s.side);
        v("arrived", s.arrived);
        v("held_throttle", s.held_throttle);
        v("recovering", s.recovering);
        v("slot_tick", s.slot_tick);
        v("data", s.data);
    }
};

// data/ai/f16_pilot.csv, all keys but those of the hands (flight/manoeuvre.hpp), and what
// ground.hpp needs; SI units, angles in radians.
struct PilotData {
    double turn_time = 0.0;          // s, to point the flight path where it should
    double bank = 0.0;               // rad, the most
    double climb_time = 0.0;         // s, of the last part of a change of altitude
    double climb_load = 0.0;         // m/s^2, to begin and end a climb
    double climb_angle = 0.0;        // rad, the steepest
    double throttle_gain = 0.0;      // for each m/s too slow
    double throttle_integral = 0.0;  // the same for each second of it
    double throttle_damping = 0.0;   // less for each m/s^2 it speeds up
    double brake_at = 0.0;           // m/s too fast: speed brake
    double slowest = 0.0;            // m/s, calibrated airspeed
    double climb_none = 0.0;         // g it could pull: with so few no climb
    double climb_full = 0.0;         // and with so many the steepest
    double keep = 0.0;               // m above the ground
    double keep_look = 0.0;          // s, how far ahead it looks for that
    double route_climb_angle = 0.0;  // rad, the steepest on a route
    double route_time = 0.0;         // s, to get back to the line
    double route_intercept = 0.0;    // rad, the steepest way back to it
    double route_cut = 0.0;          // m, how far from a steerpoint a turn may pass
    double route_roll = 0.0;         // s, by which a turn begins earlier, to roll into it
    double circle_bank = 0.0;        // rad
    FollowData follow;
    TrafficData traffic;
    GroundData ground;
    std::uint64_t fingerprint = 0;  // of every value in the files

    // Throws std::runtime_error naming the key if one is missing.
    static PilotData load(const std::filesystem::path& ai_dir);
};

// The AI pilots of one world. Create it in setup, after the Flight, which has to outlive it: it
// registers the component and the system "ai.pilots".
class Pilots {
public:
    Pilots(sim::World& world, flight::Flight& flight, const std::filesystem::path& data_dir);
    Pilots(const Pilots&) = delete;
    Pilots& operator=(const Pilots&) = delete;
    Pilots(Pilots&&) = delete;
    Pilots& operator=(Pilots&&) = delete;
    ~Pilots() = default;

    // An F-16 with a pilot who holds the track, altitude and speed it begins with. Only in the
    // air: they cannot take off yet.
    sim::Entity spawn(sim::World& world, const flight::Spawn& spawn);

    // Has a jet made by spawn() fly a route: from where it is to the steerpoint of this number and
    // on, `side` metres to the right of it. Nothing happens if the route is empty.
    void fly_route(sim::World& world, sim::Entity jet, const mission::Route& route, int number,
                   double side) const;

    // Has a jet made by spawn() follow a lead. When the lead is gone (shot down, crashed, landed),
    // it flies the route it was given before, from the steerpoint the lead had selected, or holds
    // its track without one.
    void follow(sim::World& world, sim::Entity jet, sim::SimId lead, const Slot& slot) const;

private:
    void think(sim::World& world) const;

    flight::Flight& flight_;
    PilotData data_;
};

}  // namespace viper::ai
