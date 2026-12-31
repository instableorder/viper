// The flights of one run of the game, one after the other in the same world.
// Each begins with a state that is loaded into it, and has a recording and an
// ACMI file of its own.
//
// While the sim thread runs, call this only with its mutex held.
#pragma once

#include <viper/fight/acmi_log.hpp>
#include <viper/fight/flight_world.hpp>
#include <viper/flight/flight.hpp>
#include <viper/sim/replay.hpp>
#include <viper/sim/snapshot.hpp>
#include <viper/sim/world.hpp>

#include <cstdint>
#include <filesystem>
#include <optional>
#include <vector>

namespace viper::app {

class Flights {
public:
    // Where the first flight is written to, empty: nowhere. The next one gets
    // "-2" before the extension, and so on.
    struct Files {
        std::filesystem::path recording;
        std::filesystem::path acmi;
    };

    Flights(sim::World& world, fight::FlightWorld& flying, Files files);

    // End the flight and begin one with this state (fight::start_state(), or a
    // saved snapshot). If it cannot be loaded, the world stays as it was, but the
    // files of the flight are finished.
    [[nodiscard]] sim::LoadResult begin(std::vector<std::uint8_t> state);
    // The last flight from its beginning.
    [[nodiscard]] sim::LoadResult again();
    // Finish the files of the flight, if it has any.
    void end();

    // After every tick; `jet` is the flight's view of it.
    void sample(const flight::JetView& jet);

private:
    [[nodiscard]] sim::LoadResult load(const std::vector<std::uint8_t>& state);

    sim::World& world_;
    fight::FlightWorld& flying_;
    Files files_;
    int number_ = 0;  // of the flight, from 1
    std::vector<std::uint8_t> state_;
    std::optional<sim::Recorder> recorder_;
    std::optional<fight::AcmiLog> acmi_;
};

}  // namespace viper::app
