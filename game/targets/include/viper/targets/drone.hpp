// The target drone (W03): something to shoot at that flies honestly enough
// for scenario tests. A point mass flying along its velocity in ECEF. It has a
// speed, it can pull g, and pulling g costs it speed: induced drag grows with
// the square of the load factor, thrust comes from tables of thrust to weight
// over Mach and height at two throttle settings, and the load factor is
// limited by the structure and by the lift the air can give at this dynamic
// pressure. All numbers are invented and live in data/world/drone*.csv.
//
// The drone never decides anything: a script of legs says what load factor,
// bank and throttle to fly and until when. A leg with a trigger starts when
// its condition becomes true, and its until_tick then counts from that
// moment. Plain legs count from the spawn tick; once a trigger has fired, a
// plain leg counts from the end tick of the leg before it, so a plain leg
// after a triggered one runs after it instead of being dropped. While a
// triggered leg waits, and after the last leg, the drone flies wings level at
// 1 g at the throttle of the leg before (the trim throttle at spawn if there
// was none).
//
// A leg may also end on a runtime condition instead of a tick (W08,
// Leg::until_kind): "turn until the nearest threat bears 90/180 degrees".
// The condition reads the same threat list the kOnRangeBelow trigger reads
// (the nearest munition on another side): until::kThreatBearing ends the leg
// when that threat bears until_value degrees from the drone's nose (within
// one degree), until::kThreatRange when it is within until_value metres.
// With no threat the condition never fires and the leg runs to the end of
// the scenario. A leg with an until_kind ignores its until_tick; a leg with
// neither a trigger, an until_tick nor an until_kind ends at once, which is
// how the scenario format's bare "straight" leg holds until the next
// triggered leg fires.
//
// A leg's throttle may be the hold sentinel (Leg::kThrottleHold, negative):
// the leg then flies at the hold throttle — what the leg before left, or the
// trim throttle at spawn — instead of a fixed one. Existing legs never carry
// a negative throttle, so this is additive.
//
// OnLaunchDetected and OnSeekerActive hear what the threat feed (W17) would
// show the drone (threats::ThreatSources), evaluated in the step from live
// state: the published feed is derived data that a snapshot load rebuilds, so
// "new" is kept in the drone's saved state instead. OnSeekerActive fires while
// an ActiveSeeker is heard. OnLaunchDetected fires when an Illumination or
// ActiveSeeker source appears that was not heard the step before; one that
// appears while no such leg waits is not remembered. OnRangeBelow uses the
// nearest munition (Signature category Munition) whose side differs from the
// drone's.
//
// The model is a target's, not a flight model's (as for the L1 bandit): the
// state is the ground velocity (the wind is not read, so the spawn speed is
// a ground speed), gravity is a constant kG0 along geodetic up, and there is
// no Coriolis or centrifugal term. That is below what a practice target
// needs; the F-16 flight model carries the full terms.
//
// A drone with Health.dead flies ballistically (gravity and zero-lift drag)
// to the ground. A drone that reaches the ground is dead, stops, and loses
// its RCS: a wreck is no longer a radar target.
#pragma once

#include <viper/fm/table.hpp>
#include <viper/sim/ecs.hpp>
#include <viper/sim/ids.hpp>
#include <viper/sim/vec.hpp>
#include <viper/sim/vehicle.hpp>
#include <viper/threats/threat_feed.hpp>
#include <viper/weapons/library.hpp>
#include <viper/world/decoys.hpp>
#include <viper/world/environment.hpp>
#include <viper/world/ids.hpp>

#include <array>
#include <cstdint>
#include <filesystem>
#include <string_view>
#include <vector>

namespace viper::targets {

// What starts a leg (Leg::trigger).
namespace trigger {
inline constexpr std::uint8_t kNone = 0;
inline constexpr std::uint8_t kOnLaunchDetected = 1;
inline constexpr std::uint8_t kOnRangeBelow = 2;  // trigger_value: m
inline constexpr std::uint8_t kOnSeekerActive = 3;
}  // namespace trigger

// Leg::dispense: one decoy of this kind leaves the drone when the leg starts.
// The values are world::decoy's.
namespace dispense {
inline constexpr std::uint8_t kNone = 0;
inline constexpr std::uint8_t kFlare = world::decoy::kFlare;
inline constexpr std::uint8_t kChaff = world::decoy::kChaff;
}  // namespace dispense

// What ends a leg before its until_tick (Leg::until_kind, W08). Both read the
// nearest munition on another side (the threat list the kOnRangeBelow trigger
// reads); with no threat the condition never fires. APPEND-ONLY: the values
// are saved in snapshots, so new kinds go on the end.
namespace until {
inline constexpr std::uint8_t kNone = 0;           // end at until_tick
inline constexpr std::uint8_t kThreatBearing = 1;  // until_value: deg from the nose, nearest threat
inline constexpr std::uint8_t kThreatRange = 2;    // until_value: m, nearest threat within
}  // namespace until

inline constexpr std::size_t kMaxLegs = 16;
// Launch sources a drone tells apart at once; any beyond (highest ids) are ignored.
// Only the first kMaxLaunchSources launch sources (by source id) are
// remembered per drone; a ninth source counts as new again once a lower
// id disappears from the list.
inline constexpr std::size_t kMaxLaunchSources = 8;

// One leg of the script. W08 added until_kind/until_value (the runtime end
// conditions the plan's beam/drag helper legs need — "turn until the nearest
// threat bears 90/180 degrees") and bumped Drone::kVersion to 2 with them: a
// deliberate break the snapshot format makes (a version mismatch is refused)
// while no shipped scenario uses drones.
struct Leg {
    // The throttle sentinel: fly at the hold throttle instead of `throttle`.
    // Negative values never occur in a fixed throttle, so the check is exact.
    static constexpr float kThrottleHold = -1.0F;

    std::uint32_t until_tick = 0;  // leg ends at this tick (from spawn, or from the trigger)
    float n = 1.0F;                // load factor, g
    float bank = 0.0F;             // rad, + right
    float throttle = 1.0F;         // 0 idle, 1 military, 2 afterburner, or kThrottleHold
    std::uint8_t trigger = trigger::kNone;
    float trigger_value = 0.0F;
    std::uint8_t dispense = dispense::kNone;  // cleared once acted on
    std::uint8_t until_kind = until::kNone;   // 0: end at until_tick (W08)
    float until_value = 0.0F;                 // deg (kThreatBearing) or m (kThreatRange) (W08)
};

// The tunable numbers (data/world/drone*.csv), SI units.
struct DroneData {
    double mass = 0.0;
    double wing_area = 0.0;
    double cl_max = 0.0;
    double cd0 = 0.0;
    double cd0_supersonic = 0.0;
    double mach_drag_rise = 0.0;
    double mach_supersonic = 0.0;
    double induced_k = 0.0;
    double n_max = 0.0;
    double n_min = 0.0;
    double idle_fraction = 0.0;
    double heat_idle = 0.0;
    double heat_mil = 0.0;
    double heat_ab = 0.0;
    std::array<double, 3> heat_aspect{};
    std::array<double, 3> rcs{};
    double size = 0.0;
    std::uint8_t hardness = 0;
    double health = 1.0;
    fm::Table2 twr_mil;  // thrust / weight by Mach, height above MSL (m)
    fm::Table2 twr_ab;
    world::DecoyData decoys;
    double receiver_threshold = 0.0;  // receiver.csv, for the W17 triggers

    // Reads drone.csv, drone_twr_mil.csv, drone_twr_ab.csv, receiver.csv and the decoy files
    // from a data directory's world/ folder. Throws std::runtime_error on a missing key.
    static DroneData load(const std::filesystem::path& world_dir);

    [[nodiscard]] double zero_lift_drag(double mach) const noexcept;
    // Thrust / weight at throttle 0 (idle) to 2 (afterburner), 1 = military.
    [[nodiscard]] double thrust_per_weight(double throttle, double mach,
                                           double altitude) const noexcept;
    [[nodiscard]] double heat(double throttle) const noexcept;
    // The throttle (0..2) at which thrust equals drag in level 1 g flight.
    [[nodiscard]] double trim_throttle(double speed, double altitude, double density,
                                       double sound_speed) const noexcept;
};

struct Drone {
    static constexpr sim::ComponentId kComponentId = world::component::kDrone;
    static constexpr std::string_view kComponentName = "targets.Drone";
    static constexpr sim::Persistence kPersistence = sim::Persistence::Saved;
    // 2 (W08): until_kind/until_value joined the leg. Deliberate break: the
    // header comment above explains why no shipped snapshot can hold a drone.
    // 3 (W17): launch_sources.
    static constexpr std::uint32_t kVersion = 3;

    std::array<Leg, kMaxLegs> legs{};
    std::uint8_t leg = 0;
    std::uint8_t leg_count = 0;
    std::uint8_t armed = 0;          // the current leg's trigger has fired
    std::uint8_t after_trigger = 0;  // a leg's trigger has fired since spawn
    std::uint8_t lift_limited = 0;   // the load factor was cut by lift this tick
    std::uint8_t limit_noted = 0;    // leg + 1 when a limit cut was logged for it
    std::uint8_t crashed = 0;        // reached the ground: stopped, not reported
    std::uint64_t spawn_tick = 0;
    std::uint64_t leg_start_tick = 0;  // when the triggered leg started
    std::uint64_t plain_base = 0;      // plain legs count from this tick once
                                       // a trigger has fired, not from spawn
    float hold_throttle = 1.0F;
    double mass = 0.0;  // kg, this drone's: the step flies this mass, so fuel
                        // and stores can change it after spawn
    double load = 1.0;  // load factor flown last tick
    // The illuminators and active seekers heard last step, by id; invalid = unused.
    std::array<sim::SimId, kMaxLaunchSources> launch_sources{};

    template <typename S, typename V>
    static void fields(S& s, V&& v) {
        for (auto& l : s.legs) {
            v("until_tick", l.until_tick);
            v("n", l.n);
            v("bank", l.bank);
            v("throttle", l.throttle);
            v("trigger", l.trigger);
            v("trigger_value", l.trigger_value);
            v("dispense", l.dispense);
            v("until_kind", l.until_kind);
            v("until_value", l.until_value);
        }
        v("leg", s.leg);
        v("leg_count", s.leg_count);
        v("armed", s.armed);
        v("after_trigger", s.after_trigger);
        v("lift_limited", s.lift_limited);
        v("limit_noted", s.limit_noted);
        v("crashed", s.crashed);
        v("spawn_tick", s.spawn_tick);
        v("leg_start_tick", s.leg_start_tick);
        v("plain_base", s.plain_base);
        v("hold_throttle", s.hold_throttle);
        v("mass", s.mass);
        v("load", s.load);
        for (auto& id : s.launch_sources) {
            v("launch_source", id);
        }
    }
};

struct DroneSpawn {
    double lat_deg = 0.0;
    double lon_deg = 0.0;
    double altitude = 6000.0;  // m above the ellipsoid
    double heading_deg = 0.0;  // true
    double speed = 220.0;      // m/s, ground speed (the model ignores wind)
    std::vector<Leg> legs;     // at most kMaxLegs
    std::uint8_t side = 0;
};

// Create a drone with Kinematics, Signature, Health, Drone, Emitter and
// Designation (the last two zeroed). Returns its entity; null if the script
// is longer than kMaxLegs or a leg carries an unknown trigger or dispense
// value (such a script would freeze or misbehave, so it is refused at
// spawn). The world components and DroneType must be registered first.
sim::Entity spawn_drone(sim::World& world, const world::Environment& env, const DroneData& data,
                        const DroneSpawn& spawn);

class DroneType final : public sim::VehicleType {
public:
    // Registers the Drone and weapons components. The environment and the
    // library must outlive this object; the world components must be
    // registered already.
    DroneType(sim::World& world, const world::Environment& env,
              const weapons::WeaponLibrary& library, const DroneData& data);

    [[nodiscard]] std::string_view name() const noexcept override { return "drone"; }
    void step(sim::World& world) override;
    void collect(const sim::World& world, std::vector<sim::VehicleState>& out) const override;

    sim::Entity spawn(sim::World& world, const DroneSpawn& spawn) const {
        return spawn_drone(world, env_, data_, spawn);
    }
    [[nodiscard]] const DroneData& data() const noexcept { return data_; }

private:
    struct Threat {
        sim::Vec3 ecef;
        std::uint8_t side;
    };

    // What the W17 triggers hear this step; updates drone.launch_sources.
    struct Heard {
        bool seeker = false;
        bool new_launch = false;
    };
    Heard listen(Drone& drone, sim::SimId id, const world::Kinematics& kin);

    const world::Environment& env_;
    const weapons::WeaponLibrary& library_;
    DroneData data_;
    threats::ThreatSources sources_;      // scratch, gathered every step
    std::vector<threats::Threat> heard_;  // scratch
    std::vector<Threat> threats_;         // scratch, rebuilt every step
    struct Release {
        std::uint8_t kind;
        sim::Vec3 ecef;
        sim::Vec3 velocity;
        std::uint8_t side;
    };
    std::vector<Release> releases_;  // scratch: decoys to create after the loop
};

}  // namespace viper::targets
