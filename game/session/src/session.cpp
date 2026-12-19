#include <viper/session/session.hpp>
#include <viper/world/components.hpp>

namespace viper::session {

namespace {

// The world components and commands exist before any module that creates
// entities with them: member initialisers run in declaration order, so this
// runs first, from the environment's initialiser.
world::Environment make_environment(sim::World& world, const sim::Ground* ground) {
    world::register_components(world.ecs());
    world::register_commands(world);
    world::Environment env;
    env.set_ground(ground);
    return env;
}

}  // namespace

Session::Session(sim::World& world, const std::filesystem::path& data, const sim::Ground* ground)
    : environment(make_environment(world, ground)), flight(world, data, environment) {}

}  // namespace viper::session
