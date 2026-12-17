#include <viper/core/profile.hpp>
#include <viper/sim/vehicle.hpp>
#include <viper/sim/world.hpp>

#include <algorithm>

namespace viper::sim {

Vehicles::Vehicles(World& world) : world_(world) {
    world.add_system(RateGroup::Physics, "vehicles.step", [this](World& w) {
        VIPER_PROFILE_ZONE("vehicles.step");
        for (const auto& t : types_) {
            t->step(w);
        }
    });
    world.on_loaded([this](World& w) {
        for (const auto& t : types_) {
            t->restore(w);
        }
    });
}

Vehicles::~Vehicles() = default;

void Vehicles::add_type(std::unique_ptr<VehicleType> type) {
    VehicleType* t = type.get();
    for (const CommandType c : t->command_types()) {
        world_.on_command(c, [t](World& w, const Command& cmd) { t->control(w, cmd); });
    }
    types_.push_back(std::move(type));
}

std::vector<VehicleState> Vehicles::states(const World& world) const {
    std::vector<VehicleState> out;
    for (const auto& t : types_) {
        t->collect(world, out);
    }
    std::sort(out.begin(), out.end(),
              [](const VehicleState& a, const VehicleState& b) { return a.id.value < b.id.value; });
    return out;
}

}  // namespace viper::sim
