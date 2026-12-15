// Engine-level components (ids 0-7; game components start at 8).
#pragma once

#include <viper/sim/ecs.hpp>
#include <viper/sim/ids.hpp>

#include <cstdint>
#include <string_view>

namespace viper::sim {

// Links a simulated entity to its registry record (DR-01), so a hit on the
// entity writes damage to the airframe record in the same tick.
struct PersistentRef {
    static constexpr ComponentId kComponentId = 0;
    static constexpr std::string_view kComponentName = "PersistentRef";
    static constexpr Persistence kPersistence = Persistence::Saved;
    static constexpr std::uint32_t kVersion = 1;

    PersistentId id;

    template <typename Self, typename V>
    static void fields(Self& self, V&& v) {
        v("id", self.id);
    }
};

// Register the engine components with a world's ECS.
inline void register_engine_components(Ecs& ecs) {
    ecs.register_component<PersistentRef>();
}

}  // namespace viper::sim
