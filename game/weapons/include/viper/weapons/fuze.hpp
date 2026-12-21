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
    // target), or it was a dud (struck something before it was armed).
    enum class Ending : std::uint8_t { Burst, GroundBurst, Dud, GroundDud };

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
    void finish(sim::World& world, const Round& round, Ending how, double t);
    // Where along start..end of the tick the round crosses the ground (the
    // last point at or above it), for a round that ended the tick below it.
    [[nodiscard]] double ground_crossing(const sim::Vec3& start, const sim::Vec3& end) const;

    const world::Environment& env_;
    const WeaponLibrary& library_;
    sim::EventBuffer* events_ = nullptr;
    std::vector<Candidate> candidates_;  // scratch, rebuilt every step
    std::vector<Round> rounds_;          // scratch, rebuilt every step
};

}  // namespace viper::weapons
