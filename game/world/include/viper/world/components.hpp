// The components every combat module shares: where an entity is, how it looks
// to sensors, how healthy it is, and the date. All are saved and trivially
// copyable. Owners write them; everyone else only reads.
#pragma once

#include <viper/sim/ecs.hpp>
#include <viper/sim/ids.hpp>
#include <viper/sim/sun.hpp>
#include <viper/sim/vec.hpp>
#include <viper/world/ids.hpp>

#include <array>
#include <cstdint>
#include <string_view>

namespace viper::sim {
class World;
}

namespace viper::world {

// Signature.category
namespace category {
inline constexpr std::uint8_t kAir = 0;
inline constexpr std::uint8_t kGround = 1;
inline constexpr std::uint8_t kDecoy = 2;
inline constexpr std::uint8_t kMunition = 3;
}  // namespace category

// Emitter.kind
namespace emitter {
inline constexpr std::uint8_t kNone = 0;
inline constexpr std::uint8_t kSearchRadar = 1;
inline constexpr std::uint8_t kTrackRadar = 2;
inline constexpr std::uint8_t kLaser = 3;
}  // namespace emitter

// Designation.kind
namespace designation {
inline constexpr std::uint8_t kNone = 0;
inline constexpr std::uint8_t kTrack = 1;
inline constexpr std::uint8_t kIlluminate = 2;
inline constexpr std::uint8_t kLaserSpot = 3;
}  // namespace designation

// Aspect indices into the three-value arrays of Signature.
inline constexpr std::size_t kNose = 0;
inline constexpr std::size_t kBeam = 1;
inline constexpr std::size_t kTail = 2;

// Where an entity is. Written by its owner every Physics tick.
struct Kinematics {
    static constexpr sim::ComponentId kComponentId = component::kKinematics;
    static constexpr std::string_view kComponentName = "world.Kinematics";
    static constexpr sim::Persistence kPersistence = sim::Persistence::Saved;
    static constexpr std::uint32_t kVersion = 1;

    sim::Vec3 ecef{};          // m
    sim::Vec3 velocity{};      // m/s relative to the Earth, ECEF axes
    sim::Quat attitude{};      // body -> ECEF
    sim::Vec3 acceleration{};  // m/s^2, ECEF, for sensors that estimate it

    template <typename S, typename V>
    static void fields(S& s, V&& v) {
        v("ecef", s.ecef);
        v("velocity", s.velocity);
        v("attitude", s.attitude);
        v("acceleration", s.acceleration);
    }
};

// How an entity looks to sensors. All values are game units set by data.
struct Signature {
    static constexpr sim::ComponentId kComponentId = component::kSignature;
    static constexpr std::string_view kComponentName = "world.Signature";
    static constexpr sim::Persistence kPersistence = sim::Persistence::Saved;
    static constexpr std::uint32_t kVersion = 1;

    double heat = 0.0;                       // engine source, 0 = cold
    std::array<double, 3> heat_aspect{};     // multiplier nose, beam, tail
    double skin_heat = 0.0;                  // from Mach, set by the owner
    std::array<double, 3> rcs{};             // m^2, nose, beam, tail
    double size = 0.0;                       // m, for imaging seekers
    std::uint8_t category = category::kAir;  // Air, Ground, Decoy, Munition
    std::uint8_t side = 0;
    std::uint8_t hardness = 0;  // damage class

    template <typename S, typename V>
    static void fields(S& s, V&& v) {
        v("heat", s.heat);
        v("heat_aspect", s.heat_aspect);
        v("skin_heat", s.skin_heat);
        v("rcs", s.rcs);
        v("size", s.size);
        v("category", s.category);
        v("side", s.side);
        v("hardness", s.hardness);
    }
};

// A radar or laser the entity is radiating with.
struct Emitter {
    static constexpr sim::ComponentId kComponentId = component::kEmitter;
    static constexpr std::string_view kComponentName = "world.Emitter";
    static constexpr sim::Persistence kPersistence = sim::Persistence::Saved;
    static constexpr std::uint32_t kVersion = 1;

    std::uint8_t kind = emitter::kNone;  // None, SearchRadar, TrackRadar, Laser
    std::uint8_t on = 0;
    double power = 0.0;                       // game units
    sim::Vec3 boresight_body{1.0, 0.0, 0.0};  // unit vector
    double beam_half_angle = 0.0;             // rad
    double gimbal_limit = 0.0;                // rad from body x

    template <typename S, typename V>
    static void fields(S& s, V&& v) {
        v("kind", s.kind);
        v("on", s.on);
        v("power", s.power);
        v("boresight_body", s.boresight_body);
        v("beam_half_angle", s.beam_half_angle);
        v("gimbal_limit", s.gimbal_limit);
    }
};

// What the emitter is pointed at: illumination, midcourse support, laser spot.
struct Designation {
    static constexpr sim::ComponentId kComponentId = component::kDesignation;
    static constexpr std::string_view kComponentName = "world.Designation";
    static constexpr sim::Persistence kPersistence = sim::Persistence::Saved;
    static constexpr std::uint32_t kVersion = 1;

    sim::SimId target;  // an entity, or invalid for a ground point
    sim::Vec3 point_ecef{};
    std::uint8_t kind = designation::kNone;  // None, Track, Illuminate, LaserSpot

    template <typename S, typename V>
    static void fields(S& s, V&& v) {
        v("target", s.target);
        v("point_ecef", s.point_ecef);
        v("kind", s.kind);
    }
};

struct Health {
    static constexpr sim::ComponentId kComponentId = component::kHealth;
    static constexpr std::string_view kComponentName = "world.Health";
    static constexpr sim::Persistence kPersistence = sim::Persistence::Saved;
    static constexpr std::uint32_t kVersion = 1;

    double value = 0.0;
    std::uint8_t dead = 0;

    template <typename S, typename V>
    static void fields(S& s, V&& v) {
        v("value", s.value);
        v("dead", s.dead);
    }
};

// Singleton: the sim date as days since J2000 at tick 0. The date at any tick
// is epoch_days + tick / 400 / 86400 (sim_days()), so it moves with sim time
// under time acceleration and in replays.
struct Clock {
    static constexpr sim::ComponentId kComponentId = component::kClock;
    static constexpr std::string_view kComponentName = "world.Clock";
    static constexpr sim::Persistence kPersistence = sim::Persistence::Saved;
    static constexpr std::uint32_t kVersion = 1;

    double epoch_days = 0.0;

    template <typename S, typename V>
    static void fields(S& s, V&& v) {
        v("epoch_days", s.epoch_days);
    }
};

// A flare or chaff bundle in the air (decoys.hpp).
struct Decoy {
    static constexpr sim::ComponentId kComponentId = component::kDecoy;
    static constexpr std::string_view kComponentName = "world.Decoy";
    static constexpr sim::Persistence kPersistence = sim::Persistence::Saved;
    static constexpr std::uint32_t kVersion = 1;

    std::uint8_t kind = 0;  // decoy::kFlare, decoy::kChaff
    std::uint32_t born_tick = 0;
    double drag_area_over_mass = 0.0;  // m^2/kg

    template <typename S, typename V>
    static void fields(S& s, V&& v) {
        v("kind", s.kind);
        v("born_tick", s.born_tick);
        v("drag_area_over_mass", s.drag_area_over_mass);
    }
};

// Register the world components with a world's ECS.
void register_components(sim::Ecs& ecs);

// Register the world's command handlers: command::kSetEpoch (value = the new
// Clock.epoch_days; a recorded command, so replays show the same sky).
void register_commands(sim::World& world);

// Create the Clock singleton if the world has none. Returns its entity.
sim::Entity ensure_clock(sim::Ecs& ecs, double epoch_days);

// The sim date a new world starts at (2026-10-15 18:30 UTC), days since J2000.
inline constexpr double kDefaultEpochDays = sim::days_since_j2000(2026, 10, 15, 18.5);

// Days since J2000 at a tick for a clock epoch (the one formula for sim time).
[[nodiscard]] double sim_days(double epoch_days, std::uint64_t tick) noexcept;

}  // namespace viper::world
