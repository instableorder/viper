// Fire-control radar, crude-fight slice L0/L1 (step S11a: search).
//
// Design: "Crude fight radar design (S11)" doc. One horizon-stabilised search
// scan that finds other vehicles by range, aspect and closure and writes
// them as search tracks into the platform's track table (viper/sim/track.hpp).
// Lock and single target track follow in S11b.
//
// It runs on the 100 Hz Systems tick and reads other aircraft only through
// sim::Vehicles::states(). Every look at a target is one draw from the
// radar's own random stream (Swerling 1), whatever the outcome, so the
// stream never shifts.
//
// Numbers and where they come from (sourced / derived / estimated, as in
// the design doc's survey; no flight manual, BMS or DCS data):
//   scan widths +-10/30/60 deg, gimbal 60 deg, 80 nm   sourced (APG-66/68, public)
//   beamwidth 2.9 x 4.4 deg (29 x 19 in, 9.86 GHz)   derived, theta = 70 lambda / D
//   scan rate 60 deg/s, bar spacing = el beamwidth     estimated
//   Pd 0.5 per look for 5 m^2 at 35 nm, Pfa 1e-6      estimated anchor, tunable
//   notch: ground-relative radial speed < 30 m/s       estimated, tunable
//   RCS by aspect (fighter: nose 1, beam 10, tail 3)   estimated
//   search position noise 50 m range, 0.3 deg angle    estimated
//
// State: the radar is its own entity (RadarState), linked to its platform by
// SimId, so nothing is added to the platform's entity and worlds without a
// radar hash exactly as before. Its tunables are registered only when a
// Radar is set up.
#pragma once

#include <viper/core/pcg.hpp>
#include <viper/sim/command.hpp>
#include <viper/sim/ecs.hpp>
#include <viper/sim/ground.hpp>
#include <viper/sim/ids.hpp>
#include <viper/sim/tunables.hpp>
#include <viper/sim/vec.hpp>
#include <viper/sim/vehicle.hpp>

#include <cstdint>
#include <map>
#include <string_view>

namespace viper::sim {
class World;
}

namespace viper::avionics {

namespace radar {

inline constexpr double kNmToM = 1852.0;
inline constexpr double kMaxRangeNm = 80.0;            // instrumented range (sourced)
inline constexpr double kGimbalDeg = 60.0;             // off the nose (sourced)
inline constexpr double kAzBeamwidthDeg = 2.9;         // derived
inline constexpr double kElBeamwidthDeg = 4.4;         // derived; also the bar spacing
inline constexpr double kRefRcs = 5.0;                 // m^2, the anchor's target
inline constexpr double kLnPfa = -13.815510557964274;  // ln(1e-6)
inline constexpr double kLn2 = 0.6931471805599453;
// SNR that gives Pd 0.5 at Pfa 1e-6 for Swerling 1: 0.5 = Pfa^(1/(1+S)).
inline constexpr double kSnr50 = -kLnPfa / kLn2 - 1.0;  // 18.93 (12.8 dB)
inline constexpr double kSearchRangeSigma = 50.0;       // m (estimated)
inline constexpr double kSearchAngleSigmaDeg = 0.3;     // deg (estimated)

// Swerling 1 single-look detection probability: Pd = Pfa^(1/(1+SNR)).
[[nodiscard]] double pd_swerling1(double snr) noexcept;

// Signal-to-noise ratio of a target of `rcs` m^2 at `range` m, from the
// anchor: Pd 0.5 for 5 m^2 at ref_range m.
[[nodiscard]] double snr(double range, double rcs, double ref_range) noexcept;

// Radar cross section by aspect, interpolated in decibels between the nose
// (0 deg), the beam (90 deg) and the tail (180 deg). m^2.
struct RcsTable {
    double nose = 1.0;
    double beam = 10.0;
    double tail = 3.0;
};
[[nodiscard]] double rcs(const RcsTable& t, double aspect_deg) noexcept;

// Time for one full frame of the scan, seconds.
[[nodiscard]] double frame_seconds(int az_half_width_deg, int bars, double scan_rate) noexcept;

}  // namespace radar

enum class RadarMode : std::uint8_t { Off = 0, Search = 1 };

// The radar's saved state (one entity per radar).
struct RadarState {
    static constexpr sim::ComponentId kComponentId = 24;
    static constexpr std::string_view kComponentName = "avionics.RadarState";
    static constexpr sim::Persistence kPersistence = sim::Persistence::Saved;
    static constexpr std::uint32_t kVersion = 1;

    sim::SimId platform;  // the vehicle carrying it
    RadarMode mode = RadarMode::Off;
    std::uint8_t az_half_width = 60;  // deg: 10, 30 or 60
    std::uint8_t bars = 4;            // 1, 2 or 4
    std::uint8_t range_scale = 40;    // nm, display only: 10, 20, 40, 80
    double elevation = 0.0;           // deg, centre of the bars above the horizon
    double scan_az = 0.0;             // deg from the heading, + right
    std::int8_t scan_dir = 1;         // +1 sweeping right, -1 left
    std::uint8_t bar = 0;             // 0 = top bar
    std::uint32_t frames = 0;         // completed frames
    std::uint32_t next_track_id = 1;
    std::uint64_t looks = 0;  // looks taken (statistics, tests)
    core::Pcg32 detect;       // one draw per look
    core::Pcg32 noise;        // measurement noise of detections

    template <typename S, typename V>
    static void fields(S& s, V&& v) {
        v("platform", s.platform);
        v("mode", s.mode);
        v("az_half_width", s.az_half_width);
        v("bars", s.bars);
        v("range_scale", s.range_scale);
        v("elevation", s.elevation);
        v("scan_az", s.scan_az);
        v("scan_dir", s.scan_dir);
        v("bar", s.bar);
        v("frames", s.frames);
        v("next_track_id", s.next_track_id);
        v("looks", s.looks);
        v("detect", s.detect);
        v("noise", s.noise);
    }
};

// --- commands ----------------------------------------------------------------
namespace command {
inline constexpr sim::CommandType kRadar = sim::kFirstGameCommand + 64;  // target setting, value
}  // namespace command

namespace radar_setting {
inline constexpr std::uint32_t kPower = 0;       // value 0 off, 1 on (search)
inline constexpr std::uint32_t kAzWidth = 1;     // value 10, 30 or 60 (deg, half width)
inline constexpr std::uint32_t kBars = 2;        // value 1, 2 or 4
inline constexpr std::uint32_t kElevation = 3;   // value deg, clamped to +-60
inline constexpr std::uint32_t kRangeScale = 4;  // value 10, 20, 40 or 80 (nm)
}  // namespace radar_setting

// The radars of one world. Create it in setup, after the Vehicles; it
// registers the "radar.scan" Systems system, its tunables, the radar
// command and the Track component.
class Radar {
public:
    Radar(sim::World& world, const sim::Vehicles& vehicles);
    Radar(const Radar&) = delete;
    Radar& operator=(const Radar&) = delete;
    Radar(Radar&&) = delete;
    Radar& operator=(Radar&&) = delete;
    ~Radar() = default;

    // Terrain for line-of-sight masking (setup; null: no masking). Must
    // outlive this object.
    void use_ground(const sim::Ground* ground) noexcept { ground_ = ground; }

    // Radar cross section table for one vehicle kind (setup). Kinds without
    // a table use the fighter stand-in (radar::RcsTable defaults).
    void set_rcs(std::uint32_t kind, const radar::RcsTable& table) { rcs_[kind] = table; }

    // Fit a radar to a vehicle (in a new world), switched off. Returns its entity.
    sim::Entity install(sim::World& world, sim::SimId platform);

private:
    void apply(sim::World& world, const sim::Command& c);
    void scan(sim::World& world);
    void scan_one(sim::World& world, sim::Entity radar_entity,
                  const std::vector<sim::VehicleState>& vehicles);
    [[nodiscard]] bool masked(const sim::Vec3& from, const sim::Vec3& to) const;

    const sim::Vehicles& vehicles_;
    const sim::Ground* ground_ = nullptr;
    std::map<std::uint32_t, radar::RcsTable> rcs_;
    sim::TunableHandle ref_range_;
    sim::TunableHandle scan_rate_;
    sim::TunableHandle notch_speed_;
};

}  // namespace viper::avionics
