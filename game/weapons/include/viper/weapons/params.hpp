// The parameter blocks of one weapon type, read from data/weapons/<codename>/
// (docs/plans/W04-weapon-definitions.md). This is the plain intermediate
// struct: no codename index, no fingerprint, no library; those come with
// WeaponDefinition and WeaponLibrary.
//
// Loading is strict. A missing key, an unknown key, an unknown kind word, a
// non-ascending table axis or a value that is not finite throws
// std::runtime_error with a message that names the file and the key. The
// files and the accepted words are documented in data/weapons/README.md.
#pragma once

#include <viper/fm/table.hpp>
#include <viper/sensors/infrared.hpp>
#include <viper/sensors/radar.hpp>

#include <array>
#include <cstdint>
#include <filesystem>
#include <string>

namespace viper::weapons {

enum class Propulsion : std::uint8_t { None, Rocket };
enum class GuidanceKind : std::uint8_t { None, ProNav, MidcourseThenProNav, FixedPoint, LaserHome };
enum class SeekerKind : std::uint8_t {
    None,
    Infrared,
    RadarActive,
    RadarSemiActive,
    AntiRadiation,
    Laser,
    ImagingInfrared
};
enum class FuzeKind : std::uint8_t { Impact, Proximity };
enum class LaunchKind : std::uint8_t { Rail, Eject, GroundTube };

struct Airframe {
    double mass_launch = 0.0;        // kg
    double mass_burnout = 0.0;       // kg
    double reference_area = 0.0;     // m^2
    double n_max = 0.0;              // g
    double alpha_max = 0.0;          // rad
    double alpha_max_burning = 0.0;  // rad
    double cl_alpha = 0.0;           // 1/rad
    double autopilot_tau = 0.0;      // s
    double accel_rate_limit = 0.0;   // m/s^3
    double exit_area = 0.0;          // m^2
    fm::Table1 cd0_on;               // over Mach, motor burning
    fm::Table1 cd0_off;              // over Mach, coasting
    fm::Table1 induced_k;            // over Mach
    fm::Table1 cl_max;               // over Mach
    double recovery_drag_gain = 0.0;
    double recovery_drag_time = 0.0;  // s
};

struct Motor {
    Propulsion kind = Propulsion::None;
    fm::Table1 thrust;       // N over s since ignition
    double burn_time = 0.0;  // s
    bool thrust_vectoring = false;
};

struct Guidance {
    GuidanceKind kind = GuidanceKind::None;
    double nav_gain = 0.0;
    double unlock_time = 0.0;  // s
    double g_ramp_time = 0.0;  // s
    bool gravity_compensation = false;
    bool target_accel_term = false;
    fm::Table1 loft;                 // climb angle (rad) over range to go (m); empty if absent
    double support_interval = 0.0;   // s
    double inertial_drift = 0.0;     // m/s
    double track_noise = 0.0;        // rad, the track-noise error at long range (see below)
    double track_noise_range = 0.0;  // m: below this range the track-noise error scales up
                                     // (the target stops being a point); 0 means no scaling
    // The P2 laws' own options (docs/plans/W09-guidance-laws.md). W09 P3
    // loads them from weapon.csv: the loader keys, the CSV rows and the
    // fingerprint entries landed together (the strict loader and the pinned
    // library fingerprint require it), and the pin moved with them. Every
    // weapon.csv carries the keys; the shipped weapons hold the defaults.
    bool bang_bang = false;          // laser home: false = ProNav on the spot, true = bang-bang
    double laser_dead_band = 0.0;    // rad, bang-bang: no command within this pointing error
    double impact_angle_bias = 0.0;  // rad, fixed point: bias the approach to steepen the dive;
                                     // 0 (the default) is no bias
};

struct Seeker {
    SeekerKind kind = SeekerKind::None;
    double field_of_view = 0.0;     // rad
    double gimbal_limit = 0.0;      // rad
    double track_rate_limit = 0.0;  // rad/s
    double track_tau = 0.0;         // s
    double memory_time = 0.0;       // s
    double reacquire_time = 0.0;    // s
    // The Search -> Track dwell (W10b P5, plan step 2): in Search the
    // strongest candidate above threshold must stay strongest for lock_time
    // before the seeker enters Track. 0 is the W10 door: the lock is immediate.
    double lock_time = 0.0;          // s
    double activation_range = 0.0;   // m
    double search_half_angle = 0.0;  // rad
    double search_time = 0.0;        // s
    double run_time = 0.0;           // s
    sensors::IrParams ir;
    sensors::RadarParams radar;
    double decoy_resistance = 0.0;       // 0..1, the signal discount of a rejected decoy
    double rise_gate = 0.0;              // 1/s, relative signal rise; 0 disables
    double separation_gate = 0.0;        // rad/s off the track's LOS rate; 0 disables
    double track_fov_factor = 1.0;       // (0, 1], the infrared field of view in Track
    std::uint8_t target_categories = 0;  // bit mask of world::category values
};

struct Fuze {
    FuzeKind kind = FuzeKind::Impact;
    double arm_time = 0.0;        // s
    double arm_distance = 0.0;    // m
    double trigger_radius = 0.0;  // m
    double delay_gain = 0.0;
    double damage_radius = 0.0;  // m
    double damage_at_centre = 0.0;
    // W11: the blast's falloff over distance / damage_radius is
    // (1 - x)^falloff_shape: 1 at the centre, 0 at the radius; 1 is linear,
    // above 1 steeper. Must be above 0.
    double falloff_shape = 1.0;
    // W11: the damage is scaled by a factor in [1 - s, 1 + s] drawn from the
    // munition's stream; 0 (the default) draws nothing. 0..1.
    double damage_scatter = 0.0;
    std::array<double, 4> hardness_factor{};
    std::array<double, 4> category_factor{};
};

struct Limits {
    double max_flight_time = 0.0;  // s
    double min_speed = 0.0;        // m/s
    // W07 launch zone / reaches (docs/plans/W07-flyout-and-launch-zone.md).
    // no_escape_g: the escape target's turn g for the r_no_escape bisection —
    // the g the target turns away at launch with before it runs (one value per
    // weapon, the plan's "data-defined g"). 0: no turn (an unguided dummy has
    // no evasion concept; launch_zone is not read for one).
    double no_escape_g = 0.0;  // g
    // min_g_available: the g_available floor of reaches — a closest approach
    // only counts when the round still has at least this much lift authority
    // (the plan's "g_available >= a data threshold", the third clause the P1
    // predictor deferred). 0: no floor.
    double min_g_available = 0.0;           // g
    double self_destruct_after_loss = 0.0;  // s
    double max_off_boresight = 0.0;         // rad
    double eject_speed = 0.0;               // m/s
    LaunchKind launch = LaunchKind::Rail;
    // The carrier's release interlocks: the load factor window, the pause since
    // the last release and the spacing of a ripple's stores (never below that
    // pause, or the ripple would refuse itself).
    double launch_min_nz = 0.0;         // g
    double launch_max_nz = 0.0;         // g
    double min_release_interval = 0.0;  // s
    double ripple_interval = 0.0;       // s
};

struct WeaponParams {
    std::string codename;  // the directory name
    Airframe airframe;
    Motor motor;
    Guidance guidance;
    Seeker seeker;
    Fuze fuze;
    Limits limits;
};

// Reads one weapon directory. `dir` is data/weapons/<codename>; a table
// shared with another codename (`<table>_from`) is read from its sibling
// directory. Throws std::runtime_error naming file and key on any defect.
[[nodiscard]] WeaponParams load_weapon_params(const std::filesystem::path& dir);

}  // namespace viper::weapons
