#include <viper/sim/tick.hpp>
#include <viper/sim/world.hpp>
#include <viper/world/components.hpp>
#include <viper/world/runway.hpp>

namespace viper::world {

void register_components(sim::Ecs& ecs) {
    ecs.register_component<Kinematics>();
    ecs.register_component<Signature>();
    ecs.register_component<Emitter>();
    ecs.register_component<Designation>();
    ecs.register_component<Health>();
    ecs.register_component<Clock>();
    ecs.register_component<Decoy>();
    ecs.register_component<Runway>();
}

void register_commands(sim::World& world) {
    world.on_command(command::kSetEpoch, [](sim::World& w, const sim::Command& c) {
        w.ecs().each<Clock>([&](sim::Entity, Clock& clock) { clock.epoch_days = c.value; });
    });
}

sim::Entity ensure_clock(sim::Ecs& ecs, double epoch_days) {
    sim::Entity found{};
    ecs.each<Clock>([&](sim::Entity e, Clock&) {
        if (found.is_null()) {
            found = e;
        }
    });
    if (found.is_null()) {
        found = ecs.create<Clock>();
        ecs.get<Clock>(found).epoch_days = epoch_days;
    }
    return found;
}

double sim_days(double epoch_days, std::uint64_t tick) noexcept {
    return epoch_days + static_cast<double>(tick) / static_cast<double>(sim::kBaseRateHz) / 86400.0;
}

}  // namespace viper::world
