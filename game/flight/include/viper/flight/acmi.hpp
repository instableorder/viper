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

#include <cstdio>
#include <filesystem>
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
    double locked_azimuth = 0.0;    // deg
    double locked_elevation = 0.0;  // deg
    double locked_range = 0.0;      // m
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

    // Samples per sim second that callers should aim for (Tacview interpolates).
    static constexpr int kRateHz = 10;

private:
    std::FILE* file_ = nullptr;
    bool first_ = true;
};

}  // namespace viper::flight
