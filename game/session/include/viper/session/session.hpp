// The composition root: builds a world from the game modules. Apps and tests
// construct a Session instead of a bare Flight, for every world, also for one
// about to load a snapshot or replay a recording.
//
// Components and systems are registered in a fixed order: world first
// (components, commands), then flight, whose systems run in registration
// order within a rate group. Later modules (weapons, targets, sites) are
// added here, in the order that keeps seekers reading the positions of the
// previous tick and munitions stepping after their targets.
#pragma once

#include <viper/flight/flight.hpp>
#include <viper/sim/ground.hpp>
#include <viper/sim/world.hpp>
#include <viper/world/environment.hpp>

#include <filesystem>

namespace viper::session {

struct Session {
    // `data` is the data directory; `ground` the terrain service, or null
    // for the flat plane at the spawn elevation (flight.use_ground can still
    // change it before populate). The ground must outlive the session.
    Session(sim::World& world, const std::filesystem::path& data, const sim::Ground* ground);
    Session(const Session&) = delete;
    Session& operator=(const Session&) = delete;

    world::Environment environment;
    flight::Flight flight;
    // weapons, targets and sites are added here, as they are built
};

}  // namespace viper::session
