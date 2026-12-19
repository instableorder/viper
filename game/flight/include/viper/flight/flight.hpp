// The flight world (M6): one F-16 (the M3 flight model) flown by the pilot's
// controls, which arrive only as sim commands (DR-02). This is what the
// HOTAS drives, what recordings capture and what replays reproduce; M7
// builds the first playable on it (terrain from M4, cockpit and HUD from M5).
//
// The controls the pilot can bind are the ControlSet below. Its order is
// part of the recording format: only append to it.
//
// The jet is a vehicle (viper/sim/vehicle.hpp): F16Vehicle (f16_vehicle.hpp)
// takes the pilot's commands, steps the flight model and reports its pose.
// The flight model's dynamic state lives in a saved component, written after
// every step and read back after a snapshot load, so snapshots, state hashes
// and replays cover the whole jet (FLCS filters, actuators and engine too).
// One aircraft for now. What all vehicles share, the ground (the terrain
// service, or a flat plane at the spawn elevation) and the air, is the
// world::Environment the session owns and Flight flies through.
//
// The jet is also an ordinary entity to everyone else: its entity carries the
// shared world components (Kinematics, Signature, Emitter, Designation,
// Health), written here after every step.
#pragma once

#include <viper/fm/f16.hpp>
#include <viper/input/controls.hpp>
#include <viper/sim/command.hpp>
#include <viper/sim/ecs.hpp>
#include <viper/sim/presentation.hpp>
#include <viper/sim/sun.hpp>
#include <viper/sim/vec.hpp>
#include <viper/sim/vehicle.hpp>
#include <viper/sim/world.hpp>
#include <viper/world/components.hpp>
#include <viper/world/environment.hpp>

#include <array>
#include <cstdint>
#include <filesystem>
#include <memory>
#include <string_view>
#include <vector>

namespace viper::flight {

// --- controls ----------------------------------------------------------------

namespace axis {
inline constexpr std::size_t kPitch = 0;
inline constexpr std::size_t kRoll = 1;
inline constexpr std::size_t kYaw = 2;
inline constexpr std::size_t kThrottle = 3;
inline constexpr std::size_t kBrakeLeft = 4;
inline constexpr std::size_t kBrakeRight = 5;
inline constexpr std::size_t kCount = 6;
}  // namespace axis

namespace action {
inline constexpr std::size_t kGearToggle = 0;
inline constexpr std::size_t kGearUp = 1;
inline constexpr std::size_t kGearDown = 2;
inline constexpr std::size_t kSpeedBrakeOut = 3;
inline constexpr std::size_t kSpeedBrakeIn = 4;
inline constexpr std::size_t kSpeedBrakeToggle = 5;
inline constexpr std::size_t kTrimNoseDown = 6;
inline constexpr std::size_t kTrimNoseUp = 7;
inline constexpr std::size_t kTrimLeftWingDown = 8;
inline constexpr std::size_t kTrimRightWingDown = 9;
inline constexpr std::size_t kTrimNoseLeft = 10;
inline constexpr std::size_t kTrimNoseRight = 11;
inline constexpr std::size_t kWheelBrakes = 12;
inline constexpr std::size_t kNwsToggle = 13;
// Local (app) actions: never sim commands.
inline constexpr std::size_t kPause = 14;
inline constexpr std::size_t kConsole = 15;
inline constexpr std::size_t kBindingScreen = 16;
inline constexpr std::size_t kCount = 17;
}  // namespace action

[[nodiscard]] const input::ControlSet& control_set();

// Bindings used when the pilot has none yet: keyboard only. The binding
// screen adds devices; known HOTAS profiles are added on top (see
// default_bindings_text()).
[[nodiscard]] std::string_view default_bindings_text();

// --- commands ----------------------------------------------------------------

namespace command {
inline constexpr sim::CommandType kAxis = sim::kFirstGameCommand + 16;    // target axis, value
inline constexpr sim::CommandType kAction = sim::kFirstGameCommand + 17;  // target action, 1/0
}  // namespace command

// --- components (ids 16+) ----------------------------------------------------

struct PilotControls {
    static constexpr sim::ComponentId kComponentId = world::component::kPilotControls;
    static constexpr std::string_view kComponentName = "flight.PilotControls";
    static constexpr sim::Persistence kPersistence = sim::Persistence::Saved;
    static constexpr std::uint32_t kVersion = 1;

    std::array<double, axis::kCount> axes{};          // as commanded
    std::array<std::uint8_t, action::kCount> held{};  // momentary actions held down
    bool gear_down = true;
    bool speed_brake = false;
    bool nosewheel_steering = true;
    double pitch_trim = 0.0;  // g
    double roll_trim = 0.0;   // deg/s, + right wing down
    double yaw_trim = 0.0;    // deg, + nose right

    template <typename S, typename V>
    static void fields(S& s, V&& v) {
        v("axes", s.axes);
        v("held", s.held);
        v("gear_down", s.gear_down);
        v("speed_brake", s.speed_brake);
        v("nosewheel_steering", s.nosewheel_steering);
        v("pitch_trim", s.pitch_trim);
        v("roll_trim", s.roll_trim);
        v("yaw_trim", s.yaw_trim);
    }
};

struct FmState {
    static constexpr sim::ComponentId kComponentId = world::component::kFmState;
    static constexpr std::string_view kComponentName = "flight.FmState";
    static constexpr sim::Persistence kPersistence = sim::Persistence::Saved;
    // 2: geoid_undulation; 3: layout and data (which build and data the values belong to)
    static constexpr std::uint32_t kVersion = 3;

    double ground_elevation = 0.0;  // m, the flat ground when no terrain is used
    double geoid_undulation = 0.0;  // m, mean sea level above the ellipsoid (air data)
    std::uint64_t layout = 0;       // fm::F16::state_layout() of the build that saved it
    std::uint64_t data = 0;         // fm::F16Data::fingerprint of the data it flew
    std::uint32_t size = 0;
    std::array<double, fm::F16::kMaxStateSize> values{};

    template <typename S, typename V>
    static void fields(S& s, V&& v) {
        v("ground_elevation", s.ground_elevation);
        v("geoid_undulation", s.geoid_undulation);
        v("layout", s.layout);
        v("data", s.data);
        v("size", s.size);
        v("values", s.values);
    }
};

// --- setup -------------------------------------------------------------------

// Nellis AFB, runway 03L threshold area (approximate, as in the M3 tests),
// until M4 provides surveyed runway coordinates.
struct Spawn {
    double lat_deg = 36.2236;
    double lon_deg = -115.0525;
    double heading_deg = 28.0;
    double elevation = 570.0;  // m, flat ground
    double fuel_fraction = 1.0;
    // External stores on stations 1 to 9 (none by default); tanks are full.
    std::array<fm::Store, fm::kStations> loadout{};
    // In the air instead (trimmed, gear up) when altitude > 0: metres above
    // the ellipsoid, true airspeed m/s.
    double altitude = 0.0;
    double tas = 0.0;
    // Steady wind at all altitudes: the true direction it blows from and its
    // speed in knots (sets the flight.wind_from and flight.wind_speed tunables).
    double wind_from_deg = 0.0;
    double wind_kt = 0.0;
    // The sim date at tick 0, days since J2000 (sun, sensors); saved in the
    // world's Clock.
    double epoch_days = world::kDefaultEpochDays;
};

// Entity kinds in the published presentation list (sim::EntityPose::kind).
namespace kind {
inline constexpr std::uint32_t kF16 = 1;
inline constexpr std::uint32_t kBandit =
    3;  // the L1 AI fighter (bandit.hpp); world/ids.hpp kind::kBandit
}  // namespace kind

// What the HUD and overlay read about the jet (presentation, DR-02).
struct JetView {
    sim::Vec3 ecef{};
    sim::Vec3 velocity{};  // relative to the Earth, ECEF axes
    sim::Quat attitude{};  // body -> ECEF
    fm::FlightData data{};
    std::array<double, axis::kCount> axes{};
    double power = 0.0;  // engine, percent
    double gear = 1.0;   // 0 up .. 1 down
    bool speed_brake = false;
    bool nws = true;
    double pitch_trim = 0.0, roll_trim = 0.0, yaw_trim = 0.0;
    // The sim date, days since J2000: where the renderer puts the sun.
    double sim_days = 0.0;

    static JetView lerp(const JetView& a, const JetView& b, double t);
};

class F16Vehicle;

// The flight game for one world: the vehicle types (the player's F-16 for
// now), flying through the session's environment. Create it for every world,
// also for one about to load a snapshot or replay a recording; it registers
// types, systems and command handlers. The world components must already be
// registered (the session does it) and the environment must outlive it.
class Flight {
public:
    Flight(sim::World& world, const std::filesystem::path& data_dir, world::Environment& env);
    Flight(const Flight&) = delete;
    Flight& operator=(const Flight&) = delete;
    Flight(Flight&&) = delete;
    Flight& operator=(Flight&&) = delete;
    ~Flight();

    // Put the jet on the runway, engine running at idle, in a new world.
    void populate(sim::World& world, const Spawn& spawn = {});

    // Fly over this ground (the M4 terrain service) instead of the flat
    // plane at the spawn elevation, with mean sea level this far above the
    // ellipsoid (geoid undulation N, m; for the air data and altitude). Call
    // before populate(); the ground must outlive this object. Recordings
    // replay only over the same ground; the undulation is saved with the
    // jet, so a replay restores it from the recording.
    void use_ground(const sim::Ground* ground, double geoid_undulation = 0.0) noexcept {
        env_.set_ground(ground);
        env_.atmosphere().geoid_undulation = geoid_undulation;
    }

    // The player's own data (cockpit, HUD) and every entity to show, for
    // the presentation buffer.
    [[nodiscard]] JetView view(const sim::World& world) const;
    [[nodiscard]] std::vector<sim::EntityPose> entities(const sim::World& world) const;
    [[nodiscard]] const fm::F16& jet() const noexcept;

    // What the vehicles fly through, for vehicle types added later (setup).
    [[nodiscard]] world::Environment& environment() noexcept { return env_; }
    [[nodiscard]] const world::Environment& environment() const noexcept { return env_; }

    // The vehicle types of this world, for adding more (setup only).
    [[nodiscard]] sim::Vehicles& vehicles() noexcept { return *vehicles_; }
    [[nodiscard]] const sim::Vehicles& vehicles() const noexcept { return *vehicles_; }

private:
    void update_wind(const sim::World& world);

    world::Environment& env_;
    sim::TunableHandle wind_from_;
    sim::TunableHandle wind_speed_;
    std::unique_ptr<sim::Vehicles> vehicles_;
    F16Vehicle* f16_ = nullptr;  // owned by vehicles_
};

}  // namespace viper::flight
