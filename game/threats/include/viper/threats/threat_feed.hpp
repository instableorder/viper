// The threat feed (docs/plans/W17-threat-feed.md): for every receiver, what is
// looking at it and shooting at it. A receiver is an entity with Kinematics and
// an air Signature (the jet, drones).
//
// Derived data, not state: not saved, not hashed. The set of threats is a pure
// function of saved state; `new_this_update` compares against the previous
// update and is run-local.
//
// threats.feed is a Systems system registered after weapons.support, so it sees
// that tick's seeker and support writes. radar.scan registers later (in Fight),
// so a jet radar lock reaches the feed one Systems period (10 ms) late.
#pragma once

#include <viper/sim/ids.hpp>
#include <viper/sim/tick.hpp>
#include <viper/sim/world.hpp>
#include <viper/weapons/library.hpp>
#include <viper/world/components.hpp>
#include <viper/world/environment.hpp>

#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <map>
#include <span>
#include <vector>

namespace viper::threats {

enum class ThreatKind : std::uint8_t {
    SearchRadar,   // a search emitter's beam covers me
    TrackRadar,    // an emitter designates me (Track)
    Illumination,  // an emitter designates me (Illuminate): launch likely or under way
    ActiveSeeker,  // a munition's radiating radar seeker covers me
    LaserSpot,     // I am designated by a laser
};

struct Threat {
    ThreatKind kind = ThreatKind::SearchRadar;
    sim::SimId source;       // emitter owner or munition
    std::uint16_t type = 0;  // weapon type for a munition; 0 for an emitter (no site types yet)
    double bearing_body[2] = {};  // azimuth (right positive), elevation (up positive), rad
    double signal = 0.0;          // received strength, game units
    std::uint8_t new_this_update = 0;
};

struct Launch {
    sim::SimId launcher;
    std::uint16_t type = 0;  // weapon type
    sim::Tick tick = 0;      // tick of the spawn
};

inline constexpr std::size_t kLaunchRingSize = 32;

// The receiver threshold from receiver.csv in `world_dir`.
[[nodiscard]] double load_receiver_threshold(const std::filesystem::path& world_dir);

// The inclusion rules of the plan, on live world state: the feed and the drone
// triggers share them. `gather` once, then ask for any number of receivers.
class ThreatSources {
public:
    void gather(const sim::World& world, const weapons::WeaponLibrary& library);
    // Appends what `receiver` notices, unsorted, new_this_update not set.
    void heard_by(const world::Environment& env, double threshold, sim::SimId receiver,
                  const world::Kinematics& me, std::vector<Threat>& out) const;

private:
    struct EmitterSource {
        sim::SimId id;
        world::Kinematics kin;
        world::Emitter emitter;
        world::Designation designation;  // kNone without one
    };
    struct SeekerSource {
        sim::SimId id;
        std::uint16_t type = 0;
        sim::Vec3 ecef{};
        sim::Vec3 axis{};
        double half_angle = 0.0;
    };

    std::vector<EmitterSource> emitters_;
    std::vector<SeekerSource> seekers_;
};

class ThreatFeed {
public:
    // Reads receiver.csv from `world_dir`. The environment and the library must
    // outlive the feed and the world's steps.
    ThreatFeed(sim::World& world, const world::Environment& env,
               const weapons::WeaponLibrary& library, const std::filesystem::path& world_dir);
    ThreatFeed(const ThreatFeed&) = delete;
    ThreatFeed& operator=(const ThreatFeed&) = delete;
    ThreatFeed(ThreatFeed&&) = delete;
    ThreatFeed& operator=(ThreatFeed&&) = delete;
    ~ThreatFeed() = default;

    // Sorted by signal, strongest first; empty for an unknown receiver.
    [[nodiscard]] std::span<const Threat> threats(sim::SimId receiver) const;
    // Recent launches, oldest first.
    [[nodiscard]] std::span<const Launch> launches() const { return launches_; }

    // One Systems tick; registered as the system.
    void update(const sim::World& world);
    // After a snapshot load: drops everything from before it and recomputes,
    // with nothing marked new. The ring restarts with the rounds in flight.
    // Until the next Systems update the recomputed feed can differ from
    // the uninterrupted run's (e.g. a radar lock written after the saved
    // tick shows up early); the threat sets agree, new_this_update does
    // not have to.
    void rebuild(const sim::World& world);

private:
    void record_launches(const sim::World& world);

    const world::Environment& env_;
    const weapons::WeaponLibrary& library_;
    double threshold_ = 0.0;
    ThreatSources sources_;
    std::map<sim::SimId, std::vector<Threat>> feeds_;
    std::vector<sim::SimId> seen_munitions_;  // sorted
    std::vector<Launch> launches_;
};

}  // namespace viper::threats
