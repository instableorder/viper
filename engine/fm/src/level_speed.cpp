#include <viper/fm/atmosphere.hpp>
#include <viper/fm/f16_engine.hpp>
#include <viper/fm/level_speed.hpp>

#include <utility>

namespace viper::fm {

namespace {

constexpr double kFuel = 0.7;            // of the internal fuel: some way into a flight
constexpr double kApproachAlpha = 13.0;  // degrees
constexpr double kNorth = 36.8 * 0.017453292519943295;  // rad: gravity depends on it, a little

}  // namespace

LevelSpeed::LevelSpeed(std::shared_ptr<const F16Data> data,
                       const std::array<Store, kStations>& loadout)
    : jet_(std::move(data)) {
    jet_.set_loadout(loadout);
}

Needs LevelSpeed::needs(double altitude, double airspeed, double climb) {
    const Atmosphere air;
    const auto holds = [&](double angle) {
        return jet_.place_in_air(kNorth, 0.0, altitude, 0.0, airspeed, air, kFuel, angle);
    };
    if (holds(climb)) {
        if (jet_.flight_data(air).alpha_deg > kApproachAlpha) {
            return Needs::TooSlow;
        }
        return jet_.trim_throttle() <= F16Engine::kMilitaryThrottle ? Needs::Military
                                                                    : Needs::Afterburner;
    }
    if (climb != 0.0 && holds(0.0)) {
        return Needs::TooSteep;
    }
    // Level flight ends below the speed of sound for want of lift, above it for want of thrust.
    return airspeed < isa(altitude).sound_speed ? Needs::TooSlow : Needs::TooFast;
}

}  // namespace viper::fm
