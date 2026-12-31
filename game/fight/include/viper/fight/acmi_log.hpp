// A flight as a Tacview ACMI file: the jet, its radar and every other aircraft,
// ten samples a second.
#pragma once

#include <viper/fight/flight_world.hpp>
#include <viper/flight/acmi.hpp>
#include <viper/flight/flight.hpp>
#include <viper/sim/tick.hpp>
#include <viper/sim/world.hpp>

#include <cstdint>
#include <filesystem>
#include <set>

namespace viper::fight {

class AcmiLog {
public:
    // Begins with the world as it is.
    AcmiLog(const std::filesystem::path& file, const sim::World& world, const FlightWorld& flying);

    // False: the file cannot be written.
    [[nodiscard]] bool ok() const noexcept { return writer_.ok(); }

    // After every tick; `jet` is the flight's view of it.
    void sample(const sim::World& world, const FlightWorld& flying, const flight::JetView& jet);

private:
    flight::AcmiWriter writer_;
    sim::Tick start_;
    std::set<std::uint64_t> aircraft_;  // in the last sample
};

}  // namespace viper::fight
