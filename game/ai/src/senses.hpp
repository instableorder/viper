// How an AI pilot comes to know what they know (viper/ai/senses.hpp), for pilot.cpp.
#pragma once

#include "runway.hpp"

#include <viper/ai/senses.hpp>
#include <viper/sim/ecs.hpp>

namespace viper::ai {

// `field`: null without a runway.
[[nodiscard]] Known look_around(const sim::Ecs& ecs, sim::Entity jet, const world::Environment& env,
                                const Field* field, const PilotData& d);

}  // namespace viper::ai
