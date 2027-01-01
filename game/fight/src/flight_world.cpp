#include <viper/fight/flight_world.hpp>
#include <viper/sim/snapshot.hpp>

namespace viper::fight {

FlightWorld::FlightWorld(sim::World& world, const std::filesystem::path& data,
                         const sim::Ground* ground, std::span<const flight::StoreWeapon> replace)
    : session(world, data, ground, replace),
      fight(world, session.flight, data),
      pilots(world, session.flight, data) {}

std::vector<std::uint8_t> start_state(const Start& start, const std::filesystem::path& data,
                                      const sim::Ground* ground,
                                      std::span<const flight::StoreWeapon> replace) {
    sim::World world{start.seed};
    FlightWorld flying{world, data, ground, replace};
    flying.session.environment.atmosphere().geoid_undulation = start.geoid_undulation;
    flying.session.flight.populate(world, start.spawn);
    (void)flying.fight.populate(world, start.bandit);
    return sim::save_snapshot(world);
}

}  // namespace viper::fight
