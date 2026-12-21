// The fuze and the damage model (docs/plans/W11-fuze-and-damage.md).
//
// A munition carries a MunitionFuze (arming, the proximity delay, the closest
// approach seen). The weapons.fuze Physics system, registered after
// weapons.dynamics, reads it.
#pragma once

#include <viper/sim/ecs.hpp>
#include <viper/sim/ids.hpp>
#include <viper/sim/tick.hpp>
#include <viper/sim/vec.hpp>
#include <viper/world/ids.hpp>

#include <cstdint>
#include <string_view>

namespace viper::weapons {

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

}  // namespace viper::weapons
