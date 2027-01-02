// The F-16C Block 50 flight model: rigid body, aerodynamics, FLCS, engine,
// fuel and mass, landing gear, run at the fixed sim step (DR-02, 400 Hz).
//
// Structure: F16Data (f16_data.hpp) is everything read from data/fm, loaded
// once and shared read-only; an F16 owns only its state. A step runs the
// parts in a fixed order: sensors and flight controls (f16_flcs), engine
// (f16_engine), gear and speed-brake actuators, mass (f16_mass), then the
// rigid body over the forces of aero (f16_aero), propulsion and gear
// (f16_gear), then fuel burn. Each part is a function or class with its
// own inputs and outputs and can be tested alone.
//
// State is ECEF (DR-03): position and velocity relative to the rotating
// Earth, attitude as a quaternion from body to ECEF, and body rates relative
// to inertial space. The equations are the rigid-body equations of TP-1538
// appendix B written in the rotating ECEF frame (gravity with J2 and
// centrifugal, Coriolis), integrated with classical RK4. FLCS, actuators and
// engine are sampled once per step and held over it, like a digital system.
#pragma once

#include <viper/fm/atmosphere.hpp>
#include <viper/fm/f16_data.hpp>
#include <viper/fm/f16_mass.hpp>
#include <viper/fm/f16_stores.hpp>
#include <viper/sim/ground.hpp>
#include <viper/sim/vec.hpp>

#include <array>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <memory>
#include <span>
#include <string>
#include <vector>

namespace viper::fm {

using sim::Quat;
using sim::Vec3;

// Ground under the aircraft: any sim::Ground, normally the terrain service
// (engine/terrain); FlatTerrain is the level plane used by tests.
using Terrain = sim::Ground;
using FlatTerrain = sim::FlatGround;

// Pilot controls, normalized.
struct Controls {
    double pitch = 0.0;       // -1 full forward .. +1 full aft
    double roll = 0.0;        // -1 full left .. +1 full right
    double yaw = 0.0;         // -1 full left pedal .. +1 full right pedal
    double throttle = 0.0;    // 0 idle .. 0.77 military .. 1 full afterburner
    double pitch_trim = 0.0;  // g
    double roll_trim = 0.0;   // deg/s
    double yaw_trim = 0.0;    // deg
    double brake_left = 0.0;  // 0 .. 1
    double brake_right = 0.0;
    bool speed_brake = false;
    bool gear_down = true;
    bool nosewheel_steering = true;
};

struct BodyState {
    Vec3 position{};  // ECEF, m
    Vec3 velocity{};  // relative to the rotating Earth, ECEF axes, m/s
    Quat attitude{};  // body -> ECEF
    Vec3 omega{};     // body rates relative to inertial space, body axes, rad/s
};

// Derived quantities for instruments, tests and the HUD.
struct FlightData {
    double latitude = 0.0;   // rad
    double longitude = 0.0;  // rad
    double altitude = 0.0;   // m above mean sea level (ellipsoid - Atmosphere::geoid_undulation)
    double heading = 0.0;    // rad, true
    double pitch = 0.0;      // rad
    double roll = 0.0;       // rad
    double alpha_deg = 0.0;
    double beta_deg = 0.0;
    double tas = 0.0;  // m/s
    double cas = 0.0;  // m/s, calibrated (compressible, ISA sea level)
    double mach = 0.0;
    double qbar = 0.0;            // Pa
    double vertical_speed = 0.0;  // m/s, up
    double ground_speed = 0.0;
    double nz = 1.0;             // normal load factor, g (positive up)
    double ny = 0.0;             // lateral load factor, g
    Vec3 rates_dps{};            // body p, q, r relative to the Earth, deg/s
    double thrust = 0.0;         // N
    double fuel = 0.0;           // kg internal
    double fuel_external = 0.0;  // kg in external tanks
    double mass = 0.0;           // kg
    double xcg = 0.35;           // fraction of mac
    bool weight_on_wheels = false;
};

class F16 {
public:
    static constexpr double kStep = 1.0 / 400.0;

    // Reads data/fm for this aircraft alone (tests, tools).
    explicit F16(const std::filesystem::path& data_fm);
    // Shares data that was read once (F16Data::load); the usual way when
    // more than one aircraft flies.
    explicit F16(std::shared_ptr<const F16Data> data);

    // Parked or lined up: wheels on the terrain, struts settled, engine at
    // the given throttle.
    void place_on_ground(double lat, double lon, double heading, const Terrain& terrain,
                         double throttle = 0.0, double fuel_fraction = 1.0);
    // Trimmed 1 g wings-level flight; returns false if no trim was found.
    // The throttle that holds the trim is trim_throttle().
    bool place_in_air(double lat, double lon, double altitude, double heading, double tas,
                      const Atmosphere& atm, double fuel_fraction = 1.0, double gamma = 0.0);

    void step(const Controls& controls, const Terrain& terrain, const Atmosphere& atm);
    // Lies at this place from now on, the engine dead. Do not step() it any more.
    void come_to_rest(const Vec3& position);

    [[nodiscard]] const BodyState& state() const noexcept { return s_; }
    [[nodiscard]] FlightData flight_data(const Atmosphere& atm) const;
    [[nodiscard]] const Surfaces& surfaces() const noexcept { return flcs_.surfaces(); }
    // Fly TP-1538 control system A without the estimated roll feed-forward
    // (for comparisons with the report).
    void set_roll_feedforward(bool on) noexcept { flcs_.set_roll_feedforward(on); }
    void set_roll_limit(bool on) noexcept { flcs_.set_roll_limit(on); }
    void set_digital_servos(bool on) noexcept { flcs_.set_digital_servos(on); }
    void set_roll_prefilter(bool on) noexcept { flcs_.set_roll_prefilter(on); }
    [[nodiscard]] const F16Engine& engine() const noexcept { return engine_; }
    [[nodiscard]] double trim_throttle() const noexcept { return trim_throttle_; }
    [[nodiscard]] double gear_position() const noexcept { return gear_pos_; }
    [[nodiscard]] bool on_wheels() const noexcept { return on_ground_; }
    [[nodiscard]] double fuel() const noexcept { return fuel_; }
    void set_fuel(double kg) noexcept { fuel_ = kg; }
    [[nodiscard]] double max_fuel() const noexcept { return data_->mass.fuel_max; }
    // External stores, index 0 = station 1 (left wing tip) .. 8 = station 9.
    // Tanks are filled to the given fraction. Set the loadout before placing
    // the aircraft, so the trim belongs to it.
    void set_loadout(const std::array<Store, kStations>& stores,
                     double external_fuel_fraction = 1.0);
    // Drops what hangs on a station (a tank with its fuel).
    void release(std::size_t station) noexcept;
    [[nodiscard]] const StoresState& stores() const noexcept { return stores_; }
    // Where a store on this station is, and how it moves, for a release: the
    // station's centre of gravity in ECEF, and its velocity relative to the
    // Earth, the jet's plus the rotation term (omega relative to the Earth,
    // body axes) x (station - CG). The lever arm is the model's own: the
    // station position from the reference point, moved to the CG by the
    // current mass properties (aft and sideways). The state point is at the
    // reference height, as everywhere in fm; fm does not model the CG height
    // (0 cm for tip stores, up to about 8 cm with wing tanks). Call it before release(),
    // which changes the CG. Zero for a station that does not exist.
    struct StationState {
        Vec3 position{};
        Vec3 velocity{};
    };
    [[nodiscard]] StationState station_state(std::size_t station) const noexcept;
    [[nodiscard]] const F16Aero& aero() const noexcept { return *data_->aero; }
    [[nodiscard]] const F16Data& data() const noexcept { return *data_; }
    [[nodiscard]] double time() const noexcept { return time_; }
    // True once a step produced a value that is not a finite number. The
    // aircraft then stays at its last good state and step() does nothing.
    [[nodiscard]] bool failed() const noexcept { return failed_; }

    // Dynamic state (everything step() changes: rigid body, fuel, gear,
    // speed brake, engine, FLCS filters and actuators) as a flat list of
    // doubles, for snapshots, replay and state hashes. Tables and constants
    // are not included: they come from data_fm. Restoring the state into an
    // F16 built from the same data continues the run bit for bit.
    static constexpr std::size_t kMaxStateSize = 160;
    [[nodiscard]] std::size_t state_size() const;
    // One name per value, in layout order ("body.position.x", "flcs.integrator", ...).
    [[nodiscard]] std::vector<std::string> state_names() const;
    // Hash of the names in order: a saved state belongs to a build with the
    // same layout hash and the same data fingerprint (data().fingerprint).
    [[nodiscard]] std::uint64_t state_layout() const;
    // Returns the number of values written (state_size()), or 0 if `out` is too small.
    std::size_t save_state(std::span<double> out) const;
    // Returns false (and changes nothing) if `in` has the wrong size.
    bool load_state(std::span<const double> in);

private:
    struct Forces {
        Vec3 force{};   // body, N (aero + thrust + gear)
        Vec3 moment{};  // body, N m about the CG
        bool on_ground = false;
    };
    struct Deriv {
        Vec3 dpos, dvel;
        Quat datt;
        Vec3 domega;
    };

    [[nodiscard]] MassProperties mass() const noexcept;
    [[nodiscard]] Forces forces(const BodyState& s, const MassProperties& m, const Controls& c,
                                const Terrain& terrain, const Atmosphere& atm,
                                double steer_deg) const;
    [[nodiscard]] Deriv derivative(const BodyState& s, const MassProperties& m, const Controls& c,
                                   const Terrain& terrain, const Atmosphere& atm,
                                   double steer_deg) const;
    [[nodiscard]] FlcsSensors sensors(const Atmosphere& atm) const;
    void settle_on_ground(const Terrain& terrain, double throttle);
    template <typename Self, typename V>
    static void visit_state(Self& self, V&& v);

    std::shared_ptr<const F16Data> data_;
    F16Flcs flcs_;
    F16Engine engine_;

    BodyState s_{};
    double fuel_ = 0.0;
    StoresState stores_{};
    double gear_pos_ = 1.0;
    double sb_pos_ = 0.0;
    double trim_throttle_ = 0.0;
    double time_ = 0.0;
    Vec3 specific_force_{0.0, 0.0, -kG0};  // body, m/s^2, last step
    bool on_ground_ = false;
    bool failed_ = false;
};

// Quaternion from body to ECEF for a heading, pitch and roll (rad) in the
// local NED frame at lat, lon.
[[nodiscard]] Quat attitude_from_euler(double lat, double lon, double heading, double pitch,
                                       double roll);

}  // namespace viper::fm
