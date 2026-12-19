// The fight scenario of the crude-fight slice (step S10b): the player's F-16
// with its radar switched on, and an AI bandit some way ahead. The radar
// (S11) finds the bandit, the pilot locks it, and later (S13/S14) shoots it.
//
// Like Flight, create it for every world that should have the fight, also
// for one about to load a snapshot or replay a recording of a fight: it adds
// the bandit vehicle type and the radar, which register their components,
// systems and commands. Worlds without it hash as before.
#pragma once

#include <viper/avionics/radar.hpp>
#include <viper/flight/acmi.hpp>
#include <viper/flight/bandit.hpp>
#include <viper/flight/flight.hpp>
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
    bool radar_on = true;
};

// "straight", "weave" or "fight".
[[nodiscard]] std::optional<flight::BanditBehaviour> parse_behaviour(std::string_view s);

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

    // After Flight::populate() in a new world: fit the player's radar and
    // spawn the bandit. False if the world has no player F-16.
    bool populate(sim::World& world, const Setup& setup = {});

    // The player's F-16 (the first vehicle of kind kF16).
    [[nodiscard]] sim::SimId player(const sim::World& world) const;

    // The player's radar for an ACMI sample (presentation).
    [[nodiscard]] flight::AcmiRadar acmi_radar(const sim::World& world) const;

    [[nodiscard]] avionics::Radar& radar() noexcept { return *radar_; }
    [[nodiscard]] const avionics::Radar& radar() const noexcept { return *radar_; }
    [[nodiscard]] const flight::BanditType& bandits() const noexcept { return *bandits_; }

private:
    flight::Flight& flight_;
    flight::BanditType* bandits_ = nullptr;  // owned by the flight's vehicles
    std::unique_ptr<avionics::Radar> radar_;
};

}  // namespace viper::fight
