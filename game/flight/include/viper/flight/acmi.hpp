// Tacview ACMI export (text format 2.2) of a flight or an engagement, to look
// at it in Tacview, for instance next to a flight of the same manoeuvre from
// another simulator. Presentation only: the writer reads JetView and the
// published entity list and never touches the sim.
//
// The jet's own line (frame()) carries position, attitude and air data (CAS,
// TAS, Mach, AoA, sideslip, AGL, throttle, gear, speed brakes, fuel). A sample
// can also be opened without a jet (sample()) — a drone-vs-drone engagement
// has no player aircraft — and acmi_entities() then writes one object per
// entity of the published list (jets, drones, munitions, decoys), with type and
// colour by side and, for the munitions, speed, Mach, g, seeker state and target
// id as object properties. Times are sim seconds after ReferenceTime. With a
// radar, its scan and lock as Tacview's radar properties (filled by the caller
// from the radar's presentation, avionics::RadarView).
#pragma once

#include <viper/flight/flight.hpp>

#include <cstdint>
#include <cstdio>
#include <filesystem>
#include <set>
#include <span>
#include <string>
#include <string_view>

namespace viper::flight {

// The jet's radar for one ACMI sample. Angles relative to the jet's heading
// and the horizon (the radar's own horizon-stabilised frame).
struct AcmiRadar {
    int mode = 0;                       // 0 off, 1 search, 2 acquire, 3 track
    double azimuth = 0.0;               // deg, antenna
    double elevation = 0.0;             // deg, antenna
    double range = 0.0;                 // m, the display range
    double horizontal_beamwidth = 0.0;  // deg
    double vertical_beamwidth = 0.0;    // deg
    bool locked = false;
    double locked_azimuth = 0.0;      // deg
    double locked_elevation = 0.0;    // deg
    double locked_range = 0.0;        // m
    std::uint64_t locked_object = 0;  // SimId the radar is locked on (0: none), for LockedTarget
};

// One extra Key=Value property on an object's line, written on every sample
// (the munitions' speed, Mach, g, seeker state and target id). The value is
// pre-formatted text; the key a bare identifier.
struct AcmiProperty {
    std::string_view key;
    std::string value;
};

// Another aircraft in the sample (bandits, later missiles), drawn from its
// vehicle state.
struct AcmiObject {
    std::uint64_t id = 0;  // SimId
    sim::Vec3 ecef{};
    sim::Quat attitude{};  // body -> ECEF
    const char* type = "Medium+Air+FixedWing";
    const char* name = "Bandit";
    const char* coalition = "Enemies";
    const char* color = "Red";
};

class AcmiWriter {
public:
    // reference_time: ISO 8601 UTC, e.g. "2026-12-15T17:00:00Z".
    AcmiWriter(const std::filesystem::path& path, const std::string& title,
               const std::string& reference_time);
    AcmiWriter(const AcmiWriter&) = delete;
    AcmiWriter& operator=(const AcmiWriter&) = delete;
    AcmiWriter(AcmiWriter&&) = delete;
    AcmiWriter& operator=(AcmiWriter&&) = delete;
    ~AcmiWriter();

    [[nodiscard]] bool ok() const noexcept { return file_ != nullptr; }

    // Open one sample at `seconds` after the reference time: the #seconds
    // marker, no object. Use it, then object()/remove(), for a sample with no
    // player jet (a drone-vs-drone engagement). frame() opens the sample and
    // writes the jet in one call; do not call sample() and frame() for the
    // same sample.
    void sample(double seconds);

    // One sample at `seconds` after the reference time, the player's jet in
    // it. agl_m: height of the reference point above the ground (negative:
    // unknown, not written).
    void frame(double seconds, const JetView& v, double agl_m, const AcmiRadar* radar = nullptr);

    // Objects of the current sample (after frame() or sample()): once per
    // object per sample. undulation: mean sea level above the ellipsoid (m).
    // extra: further Key=Value properties on this sample's line (empty by
    // default), written after the object's type and name.
    void object(const AcmiObject& o, double undulation, std::span<const AcmiProperty> extra = {});
    // An object that has gone (destroyed): its last sample is the last one.
    void remove(std::uint64_t id);
    // The same for every object of earlier samples that is not one of these.
    void remove_all_but(const std::set<std::uint64_t>& ids);

    // The ACMI object id of a SimId (the player's jet is 0x1001).
    [[nodiscard]] static std::uint64_t object_id(std::uint64_t sim_id) noexcept {
        return 0x2000U + sim_id;
    }

    // Samples per sim second that callers should aim for (Tacview interpolates).
    static constexpr int kRateHz = 10;

private:
    std::FILE* file_ = nullptr;
    bool first_ = true;
    std::set<std::uint64_t> seen_;
};

// One ACMI object per entity of the published list — the Session::entities()
// shape: the jet, the drones, the munitions (sim::EntityPose, kind 100 + the
// weapon type for a round), the decoys — on the writer's current sample (frame()
// or sample()). Objects of earlier samples that are no longer in the list are
// removed, and so is a round when it bursts: the list keeps it for another
// second, at rest where it burst.
//
// Type and name follow the kind (a munition's name is in `library`), coalition
// and colour the entity's side (world::Signature::side: 0 blue, 1 red; the sim
// has no side enum), read from the world's ECS by the pose's id. A munition also
// carries its speed and Mach (from the pose's velocity and the atmosphere's
// sound speed at its position), its available g, and — when the round has a
// seeker — its seeker state and target id, as object properties; an unguided
// round has no seeker, so those properties are absent, not zero. Reads the world
// and the environment, never a Session. `poses` is written in the order given
// (the published list is sorted by id); undulation is the mean sea level above
// the ellipsoid, as for object().
void acmi_entities(AcmiWriter& writer, const sim::World& world, const world::Environment& env,
                   const weapons::WeaponLibrary& library, std::span<const sim::EntityPose> poses,
                   double undulation);

}  // namespace viper::flight
