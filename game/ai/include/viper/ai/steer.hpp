// From where a pilot wants to go to what the wings have to do: a direction becomes a lift
// direction and a load factor. Functions without state, of no particular aircraft.
#pragma once

#include <viper/sim/vec.hpp>

namespace viper::ai {

struct Lift {
    sim::Vec3 direction{};  // ECEF, unit, square to the flight path
    double load = 1.0;      // g
};

// How hard a turn may be.
struct TurnLimits {
    double time = 2.0;      // s: how soon the flight path should point there
    double side = 10.0;     // m/s^2, across; with level flight's 1 g it makes the bank
    double vertical = 5.0;  // m/s^2, up or down, beside what holds the path against gravity
};

// The lift that turns the flight path towards `wanted` (unit). `up` is the local vertical. If
// `wanted` lies straight behind, it turns right.
[[nodiscard]] Lift turn_towards(const sim::Vec3& velocity, const sim::Vec3& wanted,
                                const sim::Vec3& up, const TurnLimits& limits) noexcept;

// The climb rate, m/s, that leads to an altitude `above` metres higher (or lower) and arrives
// there without overshooting: in proportion near it, and farther away as fast as `deceleration`
// (m/s^2) still allows to level off.
[[nodiscard]] double climb_to(double above, double time, double deceleration) noexcept;

}  // namespace viper::ai
