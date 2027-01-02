// Looking around (viper/ai/senses.hpp), for pilot.cpp.
#pragma once

#include "runway.hpp"

#include <viper/ai/senses.hpp>
#include <viper/sim/ecs.hpp>
#include <viper/sim/world.hpp>

namespace viper::ai {

// Once for each decision: what the eyes and the datalink bring goes into the track table.
// `field`: null without a runway.
[[nodiscard]] Known look_around(sim::World& world, sim::Entity jet, const world::Environment& env,
                                const Field* field, const PilotData& d);

}  // namespace viper::ai
