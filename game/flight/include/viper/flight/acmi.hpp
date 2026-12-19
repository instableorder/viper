// Tacview ACMI export (text format 2.2) of the jet's flight, to look at a
// Viper flight in Tacview, for instance next to a flight of the same
// manoeuvre from another simulator. Presentation only: it reads JetView and
// never touches the sim.
//
// One object (the player's F-16) with position, attitude and air data
// (CAS, TAS, Mach, AoA, sideslip, AGL, throttle, gear, speed brakes, fuel).
// Times are sim seconds after ReferenceTime. With a radar, its scan and lock
// as Tacview's radar properties (filled by the caller from the radar's
// presentation, avionics::RadarView).
#pragma once

#include <viper/flight/flight.hpp>

#include <cstdint>
#include <cstdio>
#include <filesystem>
#include <set>
#include <string>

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

    // One sample at `seconds` after the reference time. agl_m: height of
    // the reference point above the ground (negative: unknown, not written).
    void frame(double seconds, const JetView& v, double agl_m, const AcmiRadar* radar = nullptr);

    // Other objects of the same sample: call after frame(), once per object
    // per sample. undulation: mean sea level above the ellipsoid (m).
    void object(const AcmiObject& o, double undulation);
    // An object that has gone (destroyed): its last sample is the last one.
    void remove(std::uint64_t id);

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

}  // namespace viper::flight
