// The fuze and the damage model (docs/plans/W11-fuze-and-damage.md).
//
// A munition carries a MunitionFuze (arming, the proximity delay, the closest
// approach seen). The weapons.fuze Physics system reads it after the movers.
//
// Ordering. The Physics group runs its systems in registration order (World::
// add_system appends, the step walks the list), so "after weapons.dynamics" is
// a matter of construction order: FuzeSystem takes the MunitionSystem it
// follows by reference (it must exist first), and registers itself last. It
// must also come after whatever moves the entities it tests (the flight, the
// drones): it recovers each entity's start-of-tick position from the end-of-
// tick one, so an entity that moves later in the same tick is a tick behind
// and its segment is wrong by up to one tick of travel.
#pragma once

#include <viper/sim/ecs.hpp>
#include <viper/sim/ids.hpp>
#include <viper/sim/presentation.hpp>
#include <viper/sim/vec.hpp>
#include <viper/sim/world.hpp>
#include <viper/weapons/library.hpp>
#include <viper/weapons/params.hpp>
#include <viper/world/environment.hpp>
#include <viper/world/ids.hpp>

#include <array>
#include <cstddef>
#include <cstdint>
#include <string_view>
#include <vector>

namespace viper::weapons {

class MunitionSystem;  // munition.hpp

// "No target seen yet" for MunitionFuze::min_miss, in metres. A finite number
// rather than infinity: the field is hashed and written to snapshots.
inline constexpr double kNoMiss = 1.0e9;

// The fuze state of one munition, Saved (world::component 35). Created by
// spawn_munition for every round, whatever its fuze kind.
struct MunitionFuze {
    static constexpr sim::ComponentId kComponentId = world::component::kMunitionFuze;
    static constexpr std::string_view kComponentName = "weapons.MunitionFuze";
    static constexpr sim::Persistence kPersistence = sim::Persistence::Saved;
    static constexpr std::uint32_t kVersion = 1;

    std::uint8_t armed = 0;      // latched: once armed, armed
    std::uint8_t triggered = 0;  // a proximity trigger started the delay
    sim::Vec3 launch_point{};    // ECEF, the release position (arm_distance is measured from it)
    double min_miss = kNoMiss;   // m, the smallest closest approach seen to a candidate
    std::uint32_t trigger_tick = 0;  // the tick at which the delay runs out (low 32 bits)
    sim::SimId trigger_target;       // what started the delay

    template <typename S, typename V>
    static void fields(S& s, V&& v) {
        v("armed", s.armed);
        v("triggered", s.triggered);
        v("launch_point", s.launch_point);
        v("min_miss", s.min_miss);
        v("trigger_tick", s.trigger_tick);
        v("trigger_target", s.trigger_target);
    }
};

// The smallest distance on a straight relative segment and where it occurs.
struct Approach {
    double distance = 0.0;  // m
    double t = 0.0;         // fraction of the segment, 0 at its start, 1 at its end
};

// Closest approach of a point that moves in a straight line from `rel0` to
// `rel1` (a position relative to the origin) to the origin. A point check at
// the two ends would skip a pass inside one tick: at 1500 m/s closing a tick
// is 3.75 m of travel, so a 2 m trigger radius is crossed between samples.
[[nodiscard]] Approach closest_approach(const sim::Vec3& rel0, const sim::Vec3& rel1) noexcept;

// Armed once the round is `arm_time` old and `arm_distance` from where it was
// released (both, not either). The system latches the result in
// MunitionFuze::armed; the dynamics system calls it too, for the ground.
[[nodiscard]] bool fuze_arms(const Fuze& fuze, double age, double distance_from_launch) noexcept;

// The proximity delay for a closing speed: delay_gain / closing, so a faster
// pass waits less, capped at kMaxFuzeDelay (a slow or opening pass would wait
// for ever).
inline constexpr double kMaxFuzeDelay = 0.25;  // s
[[nodiscard]] double fuze_delay(const Fuze& fuze, double closing_speed) noexcept;

// One burst's effect on one entity (docs/plans/W11-fuze-and-damage.md).
struct DamageEvent {
    sim::SimId target;
    // The shooter: the munition's launcher, not the round (which is gone a
    // second later); `weapon_type` says which weapon. The launcher itself can
    // be a target.
    sim::SimId source;
    // The round that burst (a launcher can fire two of one type in a tick, so
    // `source` and `weapon_type` alone do not tell them apart).
    sim::SimId munition;
    std::uint16_t weapon_type = 0;  // WeaponLibrary index
    double distance = 0.0;          // m, burst point to the target at the burst
    // Unit vector from the target to the burst point in the target's body
    // axes (zero at distance 0): where on the target it went off.
    sim::Vec3 direction_body{};
    bool direct = false;  // a direct hit: the falloff is not applied
};

// The damage one burst does to one target, before any scatter:
// damage_at_centre * falloff(distance / damage_radius) * category factor *
// hardness factor. A direct hit ignores the falloff. Category and hardness
// above 3 use the last factor.
[[nodiscard]] double damage_falloff(double x, double shape) noexcept;
[[nodiscard]] double damage_amount(const Fuze& fuze, double distance, bool direct,
                                   std::uint8_t category, std::uint8_t hardness) noexcept;

// What a damage event did, as the ring keeps it.
struct DamageRecord {
    // The world tick of the step that applied it (world.tick() inside the
    // system, N). The Burst/Destroyed events of that same step carry
    // published_tick N + 1 (one-shot events are published on the tick after
    // the step that made them), so this is one less than their tick.
    std::uint64_t tick = 0;
    DamageEvent event;
    // The Health the event asked for (with the scatter), before the clamp at
    // 0. Only events that reached a living entity with a positive amount are
    // recorded: nothing is logged for an event of 0 or one on an entity a
    // burst of the same tick had already killed.
    double amount = 0.0;
};

// Singleton, Saved (world::component 37): the last kDamageRingSize damage
// events, for the scenario runner, telemetry and later debrief. Created by
// the fuze system at the first recorded event, i.e. the first burst that takes
// Health off something (a world that never does has none; bursts that reach
// nothing, or only with an amount of 0, do not create it). Arrays rather than
// records: the field list takes no nested structs. Version 1 includes the
// munition id (the component is new on this branch; nothing older exists).
inline constexpr std::size_t kDamageRingSize = 32;
struct DamageLog {
    static constexpr sim::ComponentId kComponentId = world::component::kDamageLog;
    static constexpr std::string_view kComponentName = "weapons.DamageLog";
    static constexpr sim::Persistence kPersistence = sim::Persistence::Saved;
    static constexpr std::uint32_t kVersion = 1;

    std::uint64_t written = 0;  // events ever pushed; the next goes to slot written % size
    std::array<std::uint64_t, kDamageRingSize> tick{};
    std::array<sim::SimId, kDamageRingSize> target{};
    std::array<sim::SimId, kDamageRingSize> source{};
    std::array<sim::SimId, kDamageRingSize> munition{};
    std::array<std::uint16_t, kDamageRingSize> weapon_type{};
    std::array<double, kDamageRingSize> distance{};
    std::array<sim::Vec3, kDamageRingSize> direction_body{};
    std::array<std::uint8_t, kDamageRingSize> direct{};
    std::array<double, kDamageRingSize> amount{};

    template <typename S, typename V>
    static void fields(S& s, V&& v) {
        v("written", s.written);
        v("tick", s.tick);
        v("target", s.target);
        v("source", s.source);
        v("munition", s.munition);
        v("weapon_type", s.weapon_type);
        v("distance", s.distance);
        v("direction_body", s.direction_body);
        v("direct", s.direct);
        v("amount", s.amount);
    }

    // Entries held (at most kDamageRingSize) and the i-th, 0 the oldest.
    [[nodiscard]] std::size_t size() const noexcept {
        return written < kDamageRingSize ? static_cast<std::size_t>(written) : kDamageRingSize;
    }
    void push(const DamageRecord& r) noexcept;
    [[nodiscard]] DamageRecord at(std::size_t i) const noexcept;
};

// The world's damage log, or null before the first damage event.
[[nodiscard]] const DamageLog* damage_log(const sim::World& world);

// The fuze system (Physics, "weapons.fuze"). One object per world, created
// after the MunitionSystem and after whatever moves the candidates. It
// registers the weapons components and the system, and tells the dynamics
// system to leave an armed round's ground contact to it (see
// MunitionSystem::defer_ground_to_fuze). It holds references and scratch
// rebuilt every tick, so it has nothing to restore after a snapshot load.
class FuzeSystem {
public:
    FuzeSystem(sim::World& world, const world::Environment& env, const WeaponLibrary& library,
               MunitionSystem& dynamics);
    FuzeSystem(const FuzeSystem&) = delete;
    FuzeSystem& operator=(const FuzeSystem&) = delete;
    FuzeSystem(FuzeSystem&&) = delete;
    FuzeSystem& operator=(FuzeSystem&&) = delete;
    ~FuzeSystem() = default;

    // Where Burst, GroundImpact (a ground burst) and Destroyed go. Null, the
    // default, means no sink; not sim state.
    void set_event_sink(sim::EventBuffer* sink) noexcept { events_ = sink; }

    // One Physics tick; registered as the system, public for tests.
    void step(sim::World& world);

private:
    // How a round's flight ends here: it burst (on the ground or on a
    // target), or it was a dud (struck a target before it was armed). There
    // is no ground dud here: the dynamics system ends an unarmed round on the
    // ground itself (below the surface, kGround) and never defers it.
    enum class Ending : std::uint8_t { Burst, GroundBurst, Dud };

    // An entity with Health, as the tick leaves it: start and end of the tick
    // (the start recovered from the end and the velocity, see fuze.cpp).
    struct Candidate {
        sim::Entity entity{};
        sim::SimId id;
        sim::Vec3 p0{};
        sim::Vec3 p1{};
        sim::Vec3 velocity{};
        sim::Quat attitude{};
        double size = 0.0;
        std::uint8_t category = 0;
        std::uint8_t hardness = 0;
    };
    struct Round {
        sim::SimId id;
        sim::Entity entity{};
    };
    void step_round(sim::World& world, const Round& round);
    // Ends the round at fraction `t` of this tick's travel (see fuze.cpp).
    // `direct` is the entity a direct hit struck (null otherwise).
    void finish(sim::World& world, const Round& round, Ending how, double t,
                const Candidate* direct);
    // One DamageEvent per entity the burst at `point` (fraction `t` of the
    // tick) reaches, launcher included, into pending_.
    void collect_damage(sim::World& world, const Round& round, const sim::Vec3& point, double t,
                        const Candidate* direct);
    // Takes the pending events off Health, sets dead, and logs them.
    void apply_damage(sim::World& world);
    // Where along start..end of the tick the round crosses the ground (the
    // last point at or above it), for a round that ended the tick below it.
    // A round that began the tick already below the surface (spawned
    // underground) has no crossing: it returns 0, the start of the tick, and
    // the burst is there, below the surface. Documented, not clamped: no
    // shipped launch can start below ground and the start is the nearest
    // honest point.
    [[nodiscard]] double ground_crossing(const sim::Vec3& start, const sim::Vec3& end) const;

    const world::Environment& env_;
    const WeaponLibrary& library_;
    sim::EventBuffer* events_ = nullptr;
    std::vector<Candidate> candidates_;  // scratch, rebuilt every step
    std::vector<Round> rounds_;          // scratch, rebuilt every step
    struct Pending {
        DamageEvent event;
        sim::Entity target{};
        double amount = 0.0;
        bool applied = false;  // set by apply_damage: it reached a living entity
    };
    std::vector<Pending> pending_;  // scratch: events go here during the loop, applied after
};

}  // namespace viper::weapons
