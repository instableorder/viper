// Testbed world: the M2 "empty world with 1,000 dummy entities".
//
// Dummy aircraft fly over the WGS-84 ellipsoid in ECEF with J2 gravity and
// Coriolis, chase random altitude and speed targets, jink on their own random
// streams, burn fuel into registry airframe records, and get destroyed,
// respawned and damaged once a second. One of them is the "player", steered
// by throttle, pitch and roll commands. It exercises every engine mechanism
// (all four rate groups, commands, tunables, registry transactions, ECS churn
// and archetype migration, derived components) and is what the determinism,
// save/resume, replay and tick-budget tests run. It is not a flight model.
#pragma once

#include <viper/core/pcg.hpp>
#include <viper/sim/command.hpp>
#include <viper/sim/ecs.hpp>
#include <viper/sim/presentation.hpp>
#include <viper/sim/registry.hpp>
#include <viper/sim/vec.hpp>
#include <viper/sim/world.hpp>

#include <cstdint>
#include <string_view>
#include <vector>

namespace viper::testbed {

// --- components (ids 8+) --------------------------------------------------

#define VIPER_TESTBED_COMPONENT(id, name, persistence)                              \
    static constexpr sim::ComponentId kComponentId = id;                            \
    static constexpr std::string_view kComponentName = name;                        \
    static constexpr sim::Persistence kPersistence = sim::Persistence::persistence; \
    static constexpr std::uint32_t kVersion = 1

struct Position {
    VIPER_TESTBED_COMPONENT(8, "testbed.Position", Saved);
    sim::Vec3 ecef;  // metres
    template <typename S, typename V>
    static void fields(S& s, V&& v) {
        v("ecef", s.ecef);
    }
};

struct Velocity {
    VIPER_TESTBED_COMPONENT(9, "testbed.Velocity", Saved);
    sim::Vec3 ecef;  // metres per second, rotating ECEF frame
    template <typename S, typename V>
    static void fields(S& s, V&& v) {
        v("ecef", s.ecef);
    }
};

struct Autopilot {
    VIPER_TESTBED_COMPONENT(10, "testbed.Autopilot", Saved);
    double target_altitude = 0.0;  // m above a sphere of radius kSemiMajor
    double target_speed = 0.0;     // m/s, horizontal
    double turn_accel = 0.0;       // m/s^2, positive left
    template <typename S, typename V>
    static void fields(S& s, V&& v) {
        v("target_altitude", s.target_altitude);
        v("target_speed", s.target_speed);
        v("turn_accel", s.turn_accel);
    }
};

struct RandomStream {
    VIPER_TESTBED_COMPONENT(11, "testbed.RandomStream", Saved);
    core::Pcg32 rng;
    template <typename S, typename V>
    static void fields(S& s, V&& v) {
        v("rng", s.rng);
    }
};

struct Damaged {
    VIPER_TESTBED_COMPONENT(12, "testbed.Damaged", Saved);
    std::uint32_t level = 0;
    template <typename S, typename V>
    static void fields(S& s, V&& v) {
        v("level", s.level);
    }
};

struct PlayerControls {
    VIPER_TESTBED_COMPONENT(13, "testbed.PlayerControls", Saved);
    double throttle = 0.0;  // 0..1, commanded
    double pitch = 0.0;     // -1..1
    double roll = 0.0;      // -1..1
    double engine = 0.0;    // 0..1, spools towards throttle
    template <typename S, typename V>
    static void fields(S& s, V&& v) {
        v("throttle", s.throttle);
        v("pitch", s.pitch);
        v("roll", s.roll);
        v("engine", s.engine);
    }
};

// Singleton: the 1 Hz "campaign" director and its random stream.
struct Director {
    VIPER_TESTBED_COMPONENT(14, "testbed.Director", Saved);
    core::Pcg32 rng;
    std::uint64_t respawns = 0;
    template <typename S, typename V>
    static void fields(S& s, V&& v) {
        v("rng", s.rng);
        v("respawns", s.respawns);
    }
};

// Derived: recomputed at 100 Hz and after a load, never saved.
struct Kinematics {
    VIPER_TESTBED_COMPONENT(15, "testbed.Kinematics", Derived);
    double speed = 0.0;     // m/s
    double altitude = 0.0;  // m above the sphere
};

#undef VIPER_TESTBED_COMPONENT

// --- registry records ------------------------------------------------------

struct Airframe {
    static constexpr std::string_view kRecordName = "testbed.Airframe";
    static constexpr std::uint32_t kVersion = 1;
    std::uint64_t unit = 0;
    double fuel_kg = 0.0;
    double hours = 0.0;
    template <typename S, typename V>
    static void fields(S& s, V&& v) {
        v("unit", s.unit);
        v("fuel_kg", s.fuel_kg);
        v("hours", s.hours);
    }
};

struct Stock {
    static constexpr std::string_view kRecordName = "testbed.Stock";
    static constexpr std::uint32_t kVersion = 1;
    std::uint64_t unit = 0;
    std::uint32_t item = 0;
    std::int64_t count = 0;
    template <typename S, typename V>
    static void fields(S& s, V&& v) {
        v("unit", s.unit);
        v("item", s.item);
        v("count", s.count);
    }
};

// --- commands ----------------------------------------------------------------

namespace command {
inline constexpr sim::CommandType kThrottle = sim::kFirstGameCommand + 0;  // value 0..1
inline constexpr sim::CommandType kPitch = sim::kFirstGameCommand + 1;     // value -1..1
inline constexpr sim::CommandType kRoll = sim::kFirstGameCommand + 2;      // value -1..1
}  // namespace command

// --- setup -------------------------------------------------------------------

struct Config {
    std::uint32_t entities = 1000;  // including the player
    std::uint32_t airframes = 2000;
    std::uint32_t stocks = 5000;
};

// Register types, tunables, systems and command handlers. Call on every world,
// also on one that is about to load a snapshot.
void register_types(sim::World& world);

// Fill a new world with records and entities.
void populate(sim::World& world, const Config& config);

inline void setup(sim::World& world, const Config& config) {
    register_types(world);
    populate(world, config);
}

// What the renderer and HUD read about the player (DR-02 presentation).
struct PlayerView {
    sim::Vec3 ecef;
    sim::Vec3 velocity;
    double engine = 0.0;
    double fuel_kg = 0.0;

    static PlayerView lerp(const PlayerView& a, const PlayerView& b, double t) {
        return {a.ecef + (b.ecef - a.ecef) * t, a.velocity + (b.velocity - a.velocity) * t,
                a.engine + (b.engine - a.engine) * t, a.fuel_kg + (b.fuel_kg - a.fuel_kg) * t};
    }
};

[[nodiscard]] PlayerView player_view(const sim::World& world);
// Every aircraft (position and velocity; attitude level, along the velocity
// is not modelled in the testbed), sorted by entity.
[[nodiscard]] std::vector<sim::EntityPose> entities(const sim::World& world);

}  // namespace viper::testbed
