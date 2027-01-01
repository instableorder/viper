// The radar and the navigation computer of the player's F-16, and AI bandits for it to find.
//
// Both register components, systems, commands and tunables, so a world has
// them from the start, also one about to load a snapshot or replay a
// recording. FlightWorld (flight_world.hpp) creates this for every flight.
#pragma once

#include <viper/avionics/navigation.hpp>
#include <viper/avionics/radar.hpp>
#include <viper/flight/acmi.hpp>
#include <viper/flight/bandit.hpp>
#include <viper/flight/flight.hpp>
#include <viper/mission/route.hpp>
#include <viper/sim/ids.hpp>
#include <viper/sim/world.hpp>

#include <filesystem>
#include <memory>
#include <optional>
#include <string_view>

namespace viper::fight {

struct Setup {
    double range_nm = 25.0;    // bandit's distance from the player
    double bearing_deg = 0.0;  // off the player's heading, + right
    double altitude = 6096.0;  // m above the ellipsoid (20,000 ft)
    double speed = 230.0;      // m/s true
    double heading_deg = 0.0;  // off the line to the player: 0 = straight at it
    flight::BanditBehaviour behaviour = flight::BanditBehaviour::Fight;
};

// "RANGE,ALTITUDE[,BEHAVIOUR]": nautical miles ahead, feet, and "straight", "weave" or
// "fight" (the default). Nullopt if malformed.
[[nodiscard]] std::optional<Setup> parse_bandit(std::string_view s);

class Fight {
public:
    // data_dir: the data root (reads ai/bandit_l1.csv). Create after the
    // Flight and after Flight::use_ground().
    Fight(sim::World& world, flight::Flight& flight, const std::filesystem::path& data_dir);
    Fight(const Fight&) = delete;
    Fight& operator=(const Fight&) = delete;
    Fight(Fight&&) = delete;
    Fight& operator=(Fight&&) = delete;
    ~Fight();

    // After Flight::populate() in a new world: fit the player's radar, switched
    // on, load the route, if any, with this steerpoint selected (as Start::steerpoint), and spawn a
    // bandit if one is wanted. False if the world has no player F-16.
    bool populate(sim::World& world, const std::optional<Setup>& bandit = std::nullopt,
                  const mission::Route& route = {}, std::optional<int> steerpoint = {});

    // The player's F-16; invalid in a world without one.
    [[nodiscard]] sim::SimId player(const sim::World&) const { return flight_.player(); }

    // The steerpoint the player is guided to; nullopt without a route.
    [[nodiscard]] std::optional<avionics::Destination> destination(const sim::World& world) const;
    // The player's route, without names and speeds; empty without one.
    [[nodiscard]] mission::Route route(const sim::World& world) const;

    // The player's radar for an ACMI sample (presentation).
    [[nodiscard]] flight::AcmiRadar acmi_radar(const sim::World& world) const;

    [[nodiscard]] avionics::Radar& radar() noexcept { return *radar_; }
    [[nodiscard]] const avionics::Radar& radar() const noexcept { return *radar_; }
    [[nodiscard]] const flight::BanditType& bandits() const noexcept { return *bandits_; }

private:
    flight::Flight& flight_;
    flight::BanditType* bandits_ = nullptr;  // owned by the flight's vehicles
    std::unique_ptr<avionics::Radar> radar_;
    avionics::Navigation navigation_;
};

}  // namespace viper::fight
