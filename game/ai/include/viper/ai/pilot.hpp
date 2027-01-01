// AI pilots. Ten times a second each looks at its task and its jet and decides where to go
// (pilot.cpp); steer.hpp makes lift and load of that, and flight::Manoeuvre on the jet's entity
// takes them to the stick. In between ground.hpp sees to it that the jet stays clear of the ground.
//
// For now they have one task, to hold a track, an altitude and a speed. They see nothing but
// their own jet.
#pragma once

#include <viper/ai/ground.hpp>
#include <viper/flight/flight.hpp>
#include <viper/sim/ecs.hpp>
#include <viper/sim/world.hpp>
#include <viper/world/environment.hpp>
#include <viper/world/ids.hpp>

#include <cstdint>
#include <filesystem>
#include <string_view>

namespace viper::ai {

enum class Task : std::uint8_t { Hold = 0 };

// On the jet's entity, beside its flight::Manoeuvre.
struct Pilot {
    static constexpr sim::ComponentId kComponentId = world::component::kPilot;
    static constexpr std::string_view kComponentName = "ai.Pilot";
    static constexpr sim::Persistence kPersistence = sim::Persistence::Saved;
    static constexpr std::uint32_t kVersion = 2;  // 2: recovering

    Task task = Task::Hold;
    double track = 0.0;          // rad true, over the ground
    double altitude = 0.0;       // m above mean sea level
    double speed = 0.0;          // m/s, true airspeed
    double held_throttle = 0.0;  // what holds the speed, found while flying
    bool recovering = false;     // ground.hpp has the jet
    std::uint64_t data = 0;      // PilotData::fingerprint it flies with

    template <typename S, typename V>
    static void fields(S& s, V&& v) {
        v("task", s.task);
        v("track", s.track);
        v("altitude", s.altitude);
        v("speed", s.speed);
        v("held_throttle", s.held_throttle);
        v("recovering", s.recovering);
        v("data", s.data);
    }
};

// data/ai/f16_pilot.csv, the keys that begin with hold_, and what ground.hpp needs; SI units,
// angles in radians.
struct PilotData {
    double turn_time = 0.0;          // s, to point the flight path where it should
    double bank = 0.0;               // rad, the most
    double climb_time = 0.0;         // s, of the last part of a change of altitude
    double climb_load = 0.0;         // m/s^2, to begin and end a climb
    double climb_angle = 0.0;        // rad, the steepest
    double throttle_gain = 0.0;      // for each m/s too slow
    double throttle_integral = 0.0;  // the same for each second of it
    double throttle_damping = 0.0;   // less for each m/s^2 it speeds up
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

private:
    void think(sim::World& world) const;

    flight::Flight& flight_;
    PilotData data_;
};

}  // namespace viper::ai
