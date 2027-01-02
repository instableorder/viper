// The flight world (M6): the F-16 (the M3 flight model) flown by the pilot's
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
// What all vehicles share, the ground (the terrain service, or a flat plane at
// the spawn elevation) and the air, is the world::Environment the session owns
// and Flight flies through.
//
// The jet is also an ordinary entity to everyone else: its entity carries the
// shared world components (Kinematics, Signature, Emitter, Designation,
// Health), written here after every step.
#pragma once

#include <viper/flight/stores_control.hpp>
#include <viper/fm/f16.hpp>
#include <viper/input/bindings.hpp>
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
#include <span>
#include <string_view>
#include <vector>

namespace viper::weapons {
class WeaponLibrary;
}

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
// Stores (W06), sim actions: they reach the jet as kAction commands and do what
// kMasterArm, kSelectStation and kRelease do (below). Appended after the
// local actions: the order is the recording format.
inline constexpr std::size_t kMasterArmToggle = 17;
inline constexpr std::size_t kStationNext = 18;
inline constexpr std::size_t kWeaponRelease = 19;
inline constexpr std::size_t kCount = 20;  // of the slots in PilotControls::held (saved)
// Local too. Past kCount: the jet neither sees nor saves them.
inline constexpr std::size_t kMarkLog = 20;
inline constexpr std::size_t kViewCentre = 21;
// 22 and 23: the next and the previous steerpoint, with a command of their own.
inline constexpr std::size_t kDedSteerpoint = 24;  // local
inline constexpr std::size_t kViewChase = 25;      // local
}  // namespace action

[[nodiscard]] const input::ControlSet& control_set();

// Bindings used when the pilot has none yet: keyboard only. The binding
// screen adds devices; known HOTAS profiles are added on top (see
// default_bindings_text()).
[[nodiscard]] std::string_view default_bindings_text();

// A pilot's bindings file has no key for the actions that came after it was
// written (the stores of W06, the steerpoints), and the app only uses the
// defaults when there is no file. This adds the defaults of those actions to
// `bindings` when it has none for the action, unless a key of the default is
// already bound to something else (then that action stays unbound; the
// binding screen assigns it). Returns how many bindings it added. Actions
// added to the control set later are listed there, never removed.
std::size_t add_missing_default_bindings(input::Bindings& bindings);

// --- commands ----------------------------------------------------------------

namespace command {
inline constexpr sim::CommandType kAxis = sim::kFirstGameCommand + 16;    // target axis, value
inline constexpr sim::CommandType kAction = sim::kFirstGameCommand + 17;  // target action, 1/0
// Stores control (W06; ids.hpp reserves +18 to +21 for it).
inline constexpr sim::CommandType kMasterArm =
    sim::kFirstGameCommand + 18;  // value 0 safe, 1 armed
// target = station 0..8, or 255 (kNoStation) for "the next station holding
// the same store"; value unused. Two senses of "next": Tab cycles by station
// index; after a release the advance picks the next station holding the same
// store, alternating wings to keep the jet balanced.
inline constexpr sim::CommandType kSelectStation = sim::kFirstGameCommand + 19;
// value 1 = trigger pressed, 0 = released (ends the rest of a ripple);
// target = stores in this press (0 or 1: one; at most 9: a ripple). A ripple
// needs the trigger held: value 0 ends it after the stores already out; a new
// press during one restarts it if its first store passes the interlocks (the
// minimum interval since the last release included) and ends it if refused.
inline constexpr sim::CommandType kRelease = sim::kFirstGameCommand + 20;
// target = world::decoy::kFlare or kChaff, value 1 = pressed: one item per
// press; value 0 does nothing.
inline constexpr sim::CommandType kDispense = sim::kFirstGameCommand + 21;
}  // namespace command

// --- components (ids 16+) ----------------------------------------------------

struct PilotControls {
    static constexpr sim::ComponentId kComponentId = world::component::kPilotControls;
    static constexpr std::string_view kComponentName = "flight.PilotControls";
    static constexpr sim::Persistence kPersistence = sim::Persistence::Saved;
    static constexpr std::uint32_t kVersion = 2;  // 2: held grew from 17 to 20 (stores actions)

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

// The countermeasure dispenser, on the jet entity.
inline constexpr std::uint16_t kInitialFlares = 30;
inline constexpr std::uint16_t kInitialChaff = 30;
// Between two items of either kind.
inline constexpr std::uint32_t kMinDispenseTicks = sim::kBaseRateHz / 4;

struct Dispenser {
    static constexpr sim::ComponentId kComponentId = world::component::kDispenser;
    static constexpr std::string_view kComponentName = "flight.Dispenser";
    static constexpr sim::Persistence kPersistence = sim::Persistence::Saved;
    static constexpr std::uint32_t kVersion = 1;

    std::uint16_t flares = 0;
    std::uint16_t chaff = 0;
    std::uint32_t last_tick = 0;  // world tick (mod 2^32) of the last item

    template <typename S, typename V>
    static void fields(S& s, V&& v) {
        v("flares", s.flares);
        v("chaff", s.chaff);
        v("last_tick", s.last_tick);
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
    sim::SimId id;  // who it is among the published entities
    // The state point, the jet's centre of gravity. The store stations and the
    // design eye are measured from the 0.35 c reference point, cg_aft (up to
    // 3.5 cm) ahead of it, and a store released from a station spawns at its
    // true place. Drawn with the model's origin here, the jet is off its
    // stations by that much (x up to 3.5 cm, y up to ~6 cm with one tip
    // store, z up to ~8 cm with wing tanks: fm has no CG height): a round
    // that leaves the pylon appears that far from it. Nothing draws rounds
    // yet; when one does (the drawing lives in apps/viper — a renderer plan's
    // work; W07 is the fly-out predictor), place the jet model at the
    // reference point (ecef + R (cg_aft, -cg_right, 0)) or accept the
    // centimetres.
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
    // Stores (W06): master arm, selected station (0..8, kNoStation), what
    // hangs on each station now, and why the last release was refused
    // (refusal::k*). Snap to the newer tick when blended.
    bool master_arm = false;
    std::uint8_t selected_station = kNoStation;
    std::array<fm::Store, fm::kStations> stores{};
    std::uint8_t refusal = refusal::kNone;
    // The pre-launch (rail) seeker (W10b P4): the selected station's seeker's
    // state, for the lock tone and the lock symbol — signal against threshold,
    // and locked for Track. Zero and false while the seeker is not alive (no
    // station selected, safe, or a weapon that needs no pre-launch lock).
    // signal and threshold blend with the others; locked snaps to the newer
    // tick, like the stores above, and is the authority across a lock edge:
    // the blended signal and threshold can cross without a real lock change
    // (or mask one), so anything that must know whether the seeker holds a
    // lock — the lock tone, the lock symbol — reads seeker_locked, never
    // signal > threshold.
    double seeker_signal = 0.0;
    double seeker_threshold = 0.0;
    bool seeker_locked = false;
    // The cockpit's target picture: the jet's Designation Track (the radar's
    // lock), as the radar's filtered position in ECEF. has_target false: no
    // target symbols. shoot_cue: the shot is valid — F16Vehicle::shot_ready,
    // mirroring release()'s gates: master arm, a weapon on the selected
    // station, off the ground, inside the launch load factor window, and the
    // weapon's own lock (the rail seeker for an infrared weapon, this Track
    // for the rest). The position blends in lerp when both ticks hold a
    // target; the flags snap to the newer tick.
    bool has_target = false;
    sim::Vec3 target_ecef{};
    bool shoot_cue = false;
    // The selected store's predicted impact (W14 release cue), cached in
    // F16Vehicle every fifth Systems tick (every 20th base tick, 20 Hz).
    // impact_point blends in lerp only when
    // both ticks are valid; impact_valid snaps to the newer tick.
    sim::Vec3 impact_point{};
    bool impact_valid = false;
    // The jet's Health is dead: a burst took its last Health (W11), and it falls, or it crashed.
    // F16Vehicle::step watches the Health, logs the death once and keeps
    // this flag; a snapshot reload that restores a living Health clears it.
    // Snaps to the newer tick in lerp (copied from b, like the stores).
    bool dead = false;
    bool crashed = false;  // it lies on the ground (crash.hpp)

    static JetView lerp(const JetView& a, const JetView& b, double t);
};

class F16Vehicle;

// A store's weapon named by hand, for Flight::arm's `replace` (tests,
// scenario tools): the data/fm/stores `weapon` text is the default. A world
// without an armament flies and drops nothing (a release is refused:
// kNoWeapon).
struct StoreWeapon {
    fm::Store store;
    std::string_view weapon;
};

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

    // Add an F-16 that an AI pilot flies, by its Manoeuvre (F16Vehicle::spawn_ai).
    sim::Entity spawn_ai(sim::World& world, const Spawn& spawn);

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
    // F16Vehicle::hull_depth.
    [[nodiscard]] double hull_depth(sim::SimId id) const;
    // Where aircraft lie on the ground that crashed there.
    [[nodiscard]] static std::vector<sim::Vec3> wrecks(const sim::World& world);
    [[nodiscard]] std::vector<sim::EntityPose> entities(const sim::World& world) const;
    // The player's jet: who it is (invalid in a world without one), and its flight model.
    [[nodiscard]] sim::SimId player() const noexcept;
    [[nodiscard]] const fm::F16& jet() const noexcept;
    // The flight model of the F-16 with this id, the player's or another; null if there is none.
    [[nodiscard]] const fm::F16* jet(sim::SimId id) const noexcept;
    // The rail-seeker cache (W10b P4) lives on the jet's vehicle, beyond the
    // three display fields JetView carries — its target and axis, which the
    // release hands the round (W10b P4b) and tests read here. A narrow
    // forwarder, not the whole vehicle.
    [[nodiscard]] const RailSeeker& rail_seeker() const noexcept;

    // Connect the jet's stores to the weapons (W06): each store's `weapon`
    // text is resolved with library.find, and a release spawns the munition
    // of that type, with its Launch event in `events` (null = none). Throws
    // std::runtime_error naming the store and the weapon if a named weapon
    // is not in the library: a start-up failure, not a silent no-launch.
    // `replace` overrides the data's weapon for the stores it lists (an empty
    // name: the store launches nothing); an entry for kNone or a kind past
    // the last throws std::invalid_argument. It is setup for tests and tools
    // that the recordings and snapshots do not carry (a recording made with
    // it replays differently, loudly, without it): the shipped apps pass none.
    // Registers the weapons components (weapons::register_components), so a
    // release can spawn before (or without) the weapons' dynamics system.
    // The library and the buffer must outlive the world's steps. Setup, not
    // state: call it for every world, also one about to load a snapshot;
    // before the first step. The Session does it for its world.
    void arm(sim::World& world, const weapons::WeaponLibrary& library, sim::EventBuffer* events,
             std::span<const StoreWeapon> replace = {});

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
