// The L1 AI bandit of the crude-fight slice (step S10): something for the
// radar to find, for the pilot to lock and, later, for the missiles to hit.
//
// Flight model (L1, "believable, cheap"): a point mass flying along its
// velocity. Lift acts at right angles to the flight path, tilted by the bank
// angle; drag comes from a parabolic polar with a transonic rise; thrust
// along the flight path falls with air density. The load factor is limited
// by the structure and by the lift the air can give (cl_max), so the turn
// rate peaks near corner speed and drops off at both ends, and energy bleeds
// in a hard turn. Bank and load change at limited rates. No wind, no AoA
// dynamics, no stall departure. Every number lives in data/ai/bandit_l1.csv,
// a generic fighter of the F-16's class meant to be tuned by hand.
//
// AI (L1): one decision step on the 10 Hz Tactical tick turns a wanted
// flight-path direction into a bank and a load command ("put the lift
// vector on it"). Behaviours:
//   Straight  hold a heading, altitude and speed (a drone to shoot at)
//   Weave     the same with 30 deg heading changes every half period
//   Fight     intercept the target on a collision course; inside fight_range
//             turn hard after it with lead pursuit; with the target close
//             behind and pointing at it, break into it. Below floor_agl it
//             levels the wings and pulls up, whatever else it wanted.
// It knows where its target is exactly (no sensors of its own at L1).
//
// State: two saved components per bandit (Bandit: the motion; BanditAi:
// behaviour and the commands it gives), plus the world components the
// sensors and the fuze read — Kinematics and Signature (P4) and Health (P5:
// the bandit is a killable target) — so snapshots, hashes and replays cover
// it. The type is added only by scenarios that want bandits; worlds without
// one register nothing and hash as before.
#pragma once

#include <viper/flight/flight.hpp>
#include <viper/sim/ecs.hpp>
#include <viper/sim/ids.hpp>
#include <viper/sim/vec.hpp>
#include <viper/sim/vehicle.hpp>
#include <viper/world/ids.hpp>

#include <cstdint>
#include <filesystem>
#include <string_view>
#include <vector>

namespace viper::flight {

// The tunable numbers (data/ai/bandit_l1.csv), SI units, angles in radians.
struct BanditData {
    double mass = 0.0;
    double wing_area = 0.0;
    double cl_max = 0.0;
    double cl_alpha = 0.0;
    double cd0 = 0.0;
    double cd0_supersonic = 0.0;
    double mach_drag_rise = 0.0;
    double mach_supersonic = 0.0;
    double induced_k = 0.0;
    double thrust_mil = 0.0;
    double thrust_max = 0.0;
    double thrust_density_exponent = 0.0;
    double thrust_mach_gain = 0.0;
    double n_max = 0.0;
    double n_min = 0.0;
    double roll_rate = 0.0;  // rad/s
    double g_onset = 0.0;    // g/s
    double steer_time = 0.0;
    double floor_agl = 0.0;
    double fight_range = 0.0;
    double defend_range = 0.0;
    std::uint64_t fingerprint = 0;  // of the values, saved with every bandit

    // Throws std::runtime_error naming the file and key on a missing key.
    static BanditData load(const std::filesystem::path& csv);

    [[nodiscard]] double zero_lift_drag(double mach) const noexcept;
    // Thrust in N at throttle 0..1 (0.8 = military, 1 = full afterburner).
    [[nodiscard]] double thrust(double throttle, double density, double mach) const noexcept;
};

enum class BanditBehaviour : std::uint8_t { Straight = 0, Weave = 1, Fight = 2 };
enum class BanditStatus : std::uint8_t { Flying = 0, Crashed = 1, Destroyed = 2 };
// What the fight AI is doing (for logs, tests and the debug overlay).
enum class BanditPhase : std::uint8_t {
    Cruise = 0,
    Intercept = 1,
    Engage = 2,
    Defend = 3,
    Recover = 4
};

struct Bandit {
    static constexpr sim::ComponentId kComponentId = world::component::kBandit;
    static constexpr std::string_view kComponentName = "flight.Bandit";
    static constexpr sim::Persistence kPersistence = sim::Persistence::Saved;
    static constexpr std::uint32_t kVersion = 1;

    std::uint32_t kind = kind::kBandit;
    BanditStatus status = BanditStatus::Flying;
    sim::Vec3 ecef{};
    sim::Vec3 velocity{};  // m/s, ECEF axes
    sim::Quat attitude{};  // body -> ECEF (drawn nose: flight path + AoA)
    double bank = 0.0;     // rad about the flight path, + right wing down
    double load = 1.0;     // g along the lift direction
    double throttle = 0.8;
    std::uint64_t data = 0;  // BanditData::fingerprint it flies with

    template <typename S, typename V>
    static void fields(S& s, V&& v) {
        v("kind", s.kind);
        v("status", s.status);
        v("ecef", s.ecef);
        v("velocity", s.velocity);
        v("attitude", s.attitude);
        v("bank", s.bank);
        v("load", s.load);
        v("throttle", s.throttle);
        v("data", s.data);
    }
};

struct BanditAi {
    static constexpr sim::ComponentId kComponentId = world::component::kBanditAi;
    static constexpr std::string_view kComponentName = "flight.BanditAi";
    static constexpr sim::Persistence kPersistence = sim::Persistence::Saved;
    static constexpr std::uint32_t kVersion = 1;

    BanditBehaviour behaviour = BanditBehaviour::Straight;
    BanditPhase phase = BanditPhase::Cruise;
    sim::SimId target;           // Fight: the vehicle to fight
    double heading = 0.0;        // rad true, Straight/Weave
    double altitude = 6000.0;    // m above the ellipsoid
    double speed = 220.0;        // m/s true
    double weave_period = 40.0;  // s
    // Commands for the physics step, written on the Tactical tick.
    double cmd_bank = 0.0;  // rad
    double cmd_load = 1.0;  // g
    double cmd_throttle = 0.8;

    template <typename S, typename V>
    static void fields(S& s, V&& v) {
        v("behaviour", s.behaviour);
        v("phase", s.phase);
        v("target", s.target);
        v("heading", s.heading);
        v("altitude", s.altitude);
        v("speed", s.speed);
        v("weave_period", s.weave_period);
        v("cmd_bank", s.cmd_bank);
        v("cmd_load", s.cmd_load);
        v("cmd_throttle", s.cmd_throttle);
    }
};

struct BanditSpawn {
    double lat_deg = 0.0;
    double lon_deg = 0.0;
    double altitude = 6000.0;  // m above the ellipsoid
    double heading_deg = 0.0;  // true
    double speed = 220.0;      // m/s true
    BanditBehaviour behaviour = BanditBehaviour::Straight;
    sim::SimId target;
};

class BanditType final : public sim::VehicleType {
public:
    // Registers the components and the "bandit.ai" Tactical system. The
    // vehicles and the environment must outlive this object.
    BanditType(sim::World& world, const sim::Vehicles& vehicles, const world::Environment& env,
               const BanditData& data);

    [[nodiscard]] std::string_view name() const noexcept override { return "bandit"; }
    void step(sim::World& world) override;
    void collect(const sim::World& world, std::vector<sim::VehicleState>& out) const override;

    // Create a bandit in level flight. Returns its entity.
    sim::Entity spawn(sim::World& world, const BanditSpawn& spawn) const;

    // Take a bandit out of the fight (S13: a missile hit). It stops being
    // reported as a vehicle. False if there is no such bandit.
    static bool destroy(sim::World& world, sim::SimId id);

    [[nodiscard]] const BanditData& data() const noexcept { return data_; }

private:
    void think(sim::World& world) const;

    const sim::Vehicles& vehicles_;
    const world::Environment& env_;
    BanditData data_;
};

}  // namespace viper::flight
