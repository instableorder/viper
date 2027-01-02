// What an AI pilot knows of others. Tasks read this and never the world: who wants to know more has
// to sense it here first.
#pragma once

#include <viper/ai/motion.hpp>
#include <viper/sim/ids.hpp>

#include <optional>
#include <vector>

namespace viper::ai {

// Another aircraft, once, whatever it is known from.
struct Contact {
    sim::SimId who;
    Motion motion;
    // Shot down, crashed, or standing on the ground: nobody to follow.
    bool out = false;
    // Said on the radio, by those of the same flight.
    bool lands = false;      // an AI pilot who lands
    bool gear_down = false;  // the player's
};

struct Known {
    std::vector<Contact> aircraft;
    // From the tower, in a world with a runway.
    std::vector<Motion> near_field;  // the aircraft near the runway
    std::optional<Motion> before;    // who takes off before them
    int waiting = 0;                 // how many land before them, and have not begun the final

    [[nodiscard]] const Contact* find(sim::SimId who) const noexcept;
};

}  // namespace viper::ai
