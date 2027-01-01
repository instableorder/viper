// Which speeds the F-16 can hold, for planning: it is trimmed in the flight model, so what
// changes there changes the answer. The model has no limits for airframe or stores.
#pragma once

#include <viper/fm/f16.hpp>
#include <viper/fm/f16_data.hpp>
#include <viper/fm/f16_stores.hpp>

#include <array>
#include <cstdint>
#include <memory>

namespace viper::fm {

enum class Needs : std::uint8_t {
    Military,  // this power or less
    Afterburner,
    TooFast,   // more than there is
    TooSlow,   // above the angle of attack of an approach, or not to be held at all
    TooSteep,  // it could be held in level flight
};

class LevelSpeed {
public:
    LevelSpeed(std::shared_ptr<const F16Data> data, const std::array<Store, kStations>& loadout);

    // To fly straight in still, standard air. Altitude in m above the sea, true airspeed in m/s,
    // `climb`: the angle of the path, rad. Takes about a millisecond.
    [[nodiscard]] Needs needs(double altitude, double airspeed, double climb = 0.0);

private:
    F16 jet_;
};

}  // namespace viper::fm
