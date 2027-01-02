// The world one flies in, with every module of the game, whether a flight needs
// it or not. viper and viper_headless both build it, so that each can load what
// the other saves or records.
//
// A flight begins with a state: start_state() makes it in a world of its own,
// and Session::load_snapshot() loads it into the one that runs.
#pragma once

#include <viper/ai/pilot.hpp>
#include <viper/fight/fight.hpp>
#include <viper/flight/flight.hpp>
#include <viper/session/session.hpp>
#include <viper/sim/ground.hpp>
#include <viper/sim/world.hpp>

#include <cstdint>
#include <filesystem>
#include <optional>
#include <span>
#include <vector>

namespace viper::fight {

struct FlightWorld {
    // `ground`: the terrain, or null for flat ground at the height a flight
    // starts at. `replace`: see Session. Throws if the data cannot be read. The
    // world and the ground must outlive this.
    FlightWorld(sim::World& world, const std::filesystem::path& data, const sim::Ground* ground,
                std::span<const flight::StoreWeapon> replace = {});

    session::Session session;
    Fight fight;  // after the session has the ground: the radar keeps its address
    ai::Pilots pilots;
};

struct Start {
    std::uint64_t seed = 0;
    flight::Spawn spawn;
    // Mean sea level above the ellipsoid where the flight starts, m; kept for all
    // of it.
    double geoid_undulation = 0.0;
    std::optional<Setup> bandit;
    // AI pilots with the same jet, fuel and stores, each 300 m to the right of the one before and
    // 150 m behind, the first beside the player. With a route each flies it alone, as far to the
    // right of it as it begins; without one it holds its track. Only with a start in the air: on
    // the runway there are none, until they can take off.
    int wingmen = 0;
    mission::Route route;  // loaded into the jet; may be empty
    // The steerpoint one is guided to at first, from 1. Nullopt: the first one, or on the ground,
    // where one stands at that already, the second.
    std::optional<int> steerpoint;
    // How long before this start the route began, s: its timetable counts from there.
    double flown_s = 0.0;
};
inline constexpr int kMostWingmen = 3;

// The state a flight begins with, as a snapshot. The rest as for FlightWorld,
// which the same arguments set up. It asks the ground, so nothing else may do so
// meanwhile.
[[nodiscard]] std::vector<std::uint8_t> start_state(
    const Start& start, const std::filesystem::path& data, const sim::Ground* ground,
    std::span<const flight::StoreWeapon> replace = {});

}  // namespace viper::fight
