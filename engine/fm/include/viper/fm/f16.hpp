// The F-16C Block 50 flight model: rigid body, aerodynamics, FLCS, engine,
// fuel and mass, landing gear, run at the fixed sim step (DR-02, 400 Hz).
//
// State is ECEF (DR-03): position and velocity relative to the rotating
// Earth, attitude as a quaternion from body to ECEF, and body rates relative
// to inertial space. The equations are the rigid-body equations of TP-1538
// appendix B written in the rotating ECEF frame (gravity with J2 and
// centrifugal, Coriolis), integrated with classical RK4. FLCS, actuators and
// engine are sampled once per step and held over it, like a digital system.
#pragma once

#include <viper/fm/atmosphere.hpp>
#include <viper/fm/f16_aero.hpp>
#include <viper/fm/f16_engine.hpp>
#include <viper/fm/f16_flcs.hpp>
#include <viper/sim/vec.hpp>

#include <array>
#include <cstddef>
#include <filesystem>
#include <span>

namespace viper::fm {

using sim::Quat;
using sim::Vec3;

// Ground under the aircraft. height_above returns the height of an ECEF
// point over the surface (negative below it) and the surface normal.
class Terrain {
public:
    virtual ~Terrain() = default;
    [[nodiscard]] virtual double height_above(const Vec3& ecef, Vec3& up_ecef) const = 0;
};

// Level ground at a fixed height above the WGS-84 ellipsoid (M3 stand-in
// until the M4 terrain service).
class FlatTerrain final : public Terrain {
public:
    explicit FlatTerrain(double elevation) : elevation_(elevation) {}
    [[nodiscard]] double height_above(const Vec3& ecef, Vec3& up_ecef) const override;
    [[nodiscard]] double elevation() const noexcept { return elevation_; }

private:
    double elevation_;
};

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
    double altitude = 0.0;   // m above the ellipsoid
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
    double nz = 1.0;      // normal load factor, g (positive up)
    double ny = 0.0;      // lateral load factor, g
    Vec3 rates_dps{};     // body p, q, r relative to the Earth, deg/s
    double thrust = 0.0;  // N
    double fuel = 0.0;    // kg internal
    double mass = 0.0;    // kg
    double xcg = 0.35;    // fraction of mac
    bool weight_on_wheels = false;
};

class F16 {
public:
    static constexpr double kStep = 1.0 / 400.0;

    explicit F16(const std::filesystem::path& data_fm);

    // Parked or lined up: wheels on the terrain, struts settled, engine at
    // the given throttle.
    void place_on_ground(double lat, double lon, double heading, const Terrain& terrain,
                         double throttle = 0.0, double fuel_fraction = 1.0);
    // Trimmed 1 g wings-level flight; returns false if no trim was found.
    // The throttle that holds the trim is trim_throttle().
    bool place_in_air(double lat, double lon, double altitude, double heading, double tas,
                      const Atmosphere& atm, double fuel_fraction = 1.0, double gamma = 0.0);

    void step(const Controls& controls, const Terrain& terrain, const Atmosphere& atm);

    [[nodiscard]] const BodyState& state() const noexcept { return s_; }
    [[nodiscard]] FlightData flight_data(const Atmosphere& atm) const;
    [[nodiscard]] const Surfaces& surfaces() const noexcept { return flcs_.surfaces(); }
    // Fly TP-1538 control system A without the estimated roll feed-forward
    // (for comparisons with the report).
    void set_roll_feedforward(bool on) noexcept { flcs_.set_roll_feedforward(on); }
    [[nodiscard]] const F16Engine& engine() const noexcept { return engine_; }
    [[nodiscard]] double trim_throttle() const noexcept { return trim_throttle_; }
    [[nodiscard]] double gear_position() const noexcept { return gear_pos_; }
    [[nodiscard]] double fuel() const noexcept { return fuel_; }
    void set_fuel(double kg) noexcept { fuel_ = kg; }
    [[nodiscard]] double max_fuel() const noexcept { return fuel_max_; }
    [[nodiscard]] const F16Aero& aero() const noexcept { return aero_; }
    [[nodiscard]] double time() const noexcept { return time_; }

    // Dynamic state (everything step() changes: rigid body, fuel, gear,
    // speed brake, engine, FLCS filters and actuators) as a flat list of
    // doubles, for snapshots, replay and state hashes. Tables and constants
    // are not included: they come from data_fm. Restoring the state into an
    // F16 built from the same data continues the run bit for bit.
    static constexpr std::size_t kMaxStateSize = 160;
    [[nodiscard]] std::size_t state_size() const;
    // Returns the number of values written (state_size()), or 0 if `out` is too small.
    std::size_t save_state(std::span<double> out) const;
    // Returns false (and changes nothing) if `in` has the wrong size.
    bool load_state(std::span<const double> in);

private:
    struct Mass {
        double m;
        double ixx, iyy, izz, ixz;
        double xcg;     // fraction of mac
        double cg_aft;  // m, CG aft of the reference point
    };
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
    struct Wheel {
        double x, y, z;
        double k, c;
        bool braked;
        bool steered;
    };

    [[nodiscard]] Mass mass() const noexcept;
    [[nodiscard]] Forces forces(const BodyState& s, const Mass& m, const Controls& c,
                                const Terrain& terrain, const Atmosphere& atm,
                                double steer_deg) const;
    [[nodiscard]] Deriv derivative(const BodyState& s, const Mass& m, const Controls& c,
                                   const Terrain& terrain, const Atmosphere& atm,
                                   double steer_deg) const;
    [[nodiscard]] FlcsSensors sensors(const Atmosphere& atm) const;
    void settle_on_ground(const Terrain& terrain, double throttle);
    template <typename Self, typename V>
    static void visit_state(Self& self, V&& v);

    F16Aero aero_;
    F16Flcs flcs_;
    F16Engine engine_;
    std::array<Wheel, 3> wheels_{};
    double stroke_ = 0.3, mu_roll_ = 0.02, mu_brake_ = 0.45, mu_side_ = 0.6, slip_ = 0.3;
    double nws_max_ = 32.0, transit_ = 4.0;
    double empty_mass_ = 0.0, fuel_max_ = 0.0, ref_mass_ = 0.0;
    double cg_full_ = 0.35, cg_empty_ = 0.36;
    double ixx_ = 0.0, iyy_ = 0.0, izz_ = 0.0, ixz_ = 0.0;

    BodyState s_{};
    double fuel_ = 0.0;
    double gear_pos_ = 1.0;
    double sb_pos_ = 0.0;
    double trim_throttle_ = 0.0;
    double time_ = 0.0;
    Vec3 specific_force_{0.0, 0.0, -kG0};  // body, m/s^2, last step
    bool on_ground_ = false;
};

// Quaternion from body to ECEF for a heading, pitch and roll (rad) in the
// local NED frame at lat, lon.
[[nodiscard]] Quat attitude_from_euler(double lat, double lon, double heading, double pitch,
                                       double roll);

}  // namespace viper::fm
