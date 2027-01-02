// What those of a flight tell each other without a call one can read (radio.hpp): the game takes it
// as said, so that a player need not press a key for it. What they intend and what they have, never
// where they are: that is for the eyes and the datalink (senses.hpp).
//
// The whole flight hears it while the speaker lives, and remembers the last of it afterwards.
#pragma once

#include <viper/ai/formation.hpp>
#include <viper/ai/leg.hpp>
#include <viper/sim/ids.hpp>
#include <viper/sim/tick.hpp>

#include <array>
#include <cstddef>

namespace viper::ai {

// Who of a flight is known to be shot down or crashed: number 1 first.
using Downed = std::array<bool, static_cast<std::size_t>(kMostInFlight)>;

struct Said {
    int number = 1;          // theirs in the flight
    bool lands = false;      // an AI pilot who lands
    bool gear_down = false;  // the player's
    // Where somebody who leads goes next: the number, from 1, and the place, for the listener may
    // have another route. 0: they follow, or have none.
    int steerpoint = 0;
    Place place;
    Downed down{};  // whom they know to be
};

struct Heard {
    sim::SimId from;  // invalid: nothing yet
    sim::Tick tick = 0;
    Said said;
};

// What one pilot has heard last from each of the others.
using HeardOfFlight = std::array<Heard, static_cast<std::size_t>(kMostInFlight - 1)>;

}  // namespace viper::ai
