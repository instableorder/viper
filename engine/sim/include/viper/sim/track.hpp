// Tracks: what a platform's sensors believe about other vehicles (crude-fight
// slice, step S11; design doc "Crude fight radar design (S11)").
//
// Every sensor (the radar now; IR, datalink and the eyes later) reports what
// it sees as tracks in one table per platform, so the HUD, the MFD pages,
// missiles and later the AI read one shape and never a sensor's internals.
//
// Each track is its own entity with one saved Track component, so snapshots,
// the state hash and replays cover it. A sensor writes only its own
// platform's tracks, on its rate group; readers see them afterwards.
//
// Honesty rule: avionics, HUD, AI and missiles use only the estimates (ecef,
// velocity, range_rate). `truth` names the vehicle that caused the track and
// is for scoring, Tacview's LockedTarget and tests only.
//
// The Track component is registered by the first sensor that is set up
// (register_tracks), not with the engine components, so worlds without
// sensors keep exactly the state and snapshots they had.
#pragma once

#include <viper/core/hash.hpp>
#include <viper/sim/ecs.hpp>
#include <viper/sim/ids.hpp>
#include <viper/sim/tick.hpp>
#include <viper/sim/vec.hpp>

#include <cstdint>
#include <optional>
#include <string_view>
#include <vector>

namespace viper::sim {

class World;

enum class SensorKind : std::uint8_t { Radar = 0, Ir = 1, Datalink = 2, Visual = 3 };

enum class TrackState : std::uint8_t {
    Search = 0,  // a detection in a search scan: position only
    Firm = 1,    // tracked: position and velocity from a filter
    Coast = 2,   // tracked, but recent looks missed: extrapolated
};

struct Track {
    static constexpr ComponentId kComponentId = 1;
    static constexpr std::string_view kComponentName = "sim.Track";
    static constexpr Persistence kPersistence = Persistence::Saved;
    static constexpr std::uint32_t kVersion = 1;

    std::uint32_t id = 0;  // per-platform track number, never reused in a run
    SimId platform;        // whose table this track is in
    SensorKind sensor = SensorKind::Radar;
    TrackState state = TrackState::Search;
    Tick last_seen = 0;  // tick of the last detection
    Vec3 ecef{};         // estimated position, m
    Vec3 velocity{};     // estimated velocity, m/s, ECEF axes (valid if has_velocity)
    bool has_velocity = false;
    double range_rate = 0.0;  // m/s, negative closing (valid if has_velocity)
    bool primary = false;     // the platform's primary target (the lock)
    SimId truth;              // the vehicle that caused it: scoring, ACMI, tests only

    template <typename S, typename V>
    static void fields(S& s, V&& v) {
        v("id", s.id);
        v("platform", s.platform);
        v("sensor", s.sensor);
        v("state", s.state);
        v("last_seen", s.last_seen);
        v("ecef", s.ecef);
        v("velocity", s.velocity);
        v("has_velocity", s.has_velocity);
        v("range_rate", s.range_rate);
        v("primary", s.primary);
        v("truth", s.truth);
    }
};

// Register the Track component (setup; safe to call more than once).
void register_tracks(Ecs& ecs);

// Readers ---------------------------------------------------------------------

// Every track of one platform, sorted by track id. Empty if no sensor has
// registered tracks in this world.
[[nodiscard]] std::vector<Track> tracks_of(const World& world, SimId platform);

// One track by its number, if the platform has it.
[[nodiscard]] std::optional<Track> find_track(const World& world, SimId platform, std::uint32_t id);

// Writers (sensors only) ------------------------------------------------------

// The entity holding a platform's track from one sensor for one truth
// vehicle (perfect association, L0), or a null entity.
[[nodiscard]] Entity find_track_entity(const Ecs& ecs, SimId platform, SensorKind sensor,
                                       SimId truth);

// Create a track entity. The caller fills in everything but the entity.
Entity create_track(Ecs& ecs, const Track& track);

// Destroy every track of `platform` from `sensor` for which drop(track) is
// true. Not inside an ECS iteration.
template <typename Pred>
void drop_tracks(Ecs& ecs, SimId platform, SensorKind sensor, Pred&& drop) {
    if (!ecs.is_registered(Track::kComponentId)) {
        return;
    }
    std::vector<Entity> doomed;
    ecs.each<Track>([&](Entity e, const Track& t) {
        if (t.platform == platform && t.sensor == sensor && drop(t)) {
            doomed.push_back(e);
        }
    });
    for (const Entity e : doomed) {
        ecs.destroy(e);
    }
}

}  // namespace viper::sim
