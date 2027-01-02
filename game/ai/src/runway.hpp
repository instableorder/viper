// The tasks TakeOff and Land (viper/ai/runway.hpp) for pilot.cpp.
#pragma once

#include "flying.hpp"

#include <viper/ai/motion.hpp>
#include <viper/ai/pilot.hpp>
#include <viper/world/runway.hpp>

#include <optional>
#include <span>

namespace viper::ai {

// The wheels of any aircraft touch, or nearly.
[[nodiscard]] bool on_ground(const world::Environment& env, const sim::Vec3& ecef);

// The runway with everything measured from it.
struct Field {
    world::RunwayLine line;
    const world::Environment& env;
    double elevation = 0.0;  // m above the ellipsoid, at the first threshold

    Field(const world::Runway& runway, const world::Environment& environment);
    // m above the first threshold.
    [[nodiscard]] double height(const sim::Vec3& ecef) const noexcept;
};

// False when it is over: the jet flies as usual again. `before`: the one who takes off before
// them, if there is one.
[[nodiscard]] bool take_off(Pilot& p, flight::Manoeuvre& m, const world::Kinematics& k,
                            const fm::FlightData& air, const Field& field,
                            const std::optional<Motion>& before, const RunwayData& d);

// `waiting`: how many circle who land before them. Returns a course while circling, else it has
// written the Manoeuvre itself.
struct Circling {
    sim::Vec3 centre{};
    double radius = 0.0;    // m
    double altitude = 0.0;  // m above mean sea level
    double speed = 0.0;     // m/s calibrated
};
[[nodiscard]] std::optional<Circling> land(Pilot& p, flight::Manoeuvre& m,
                                           const world::Kinematics& k, const Flying& now,
                                           const fm::FlightData& air, const Field& field,
                                           std::span<const Motion> others, int waiting,
                                           const PilotData& data);

}  // namespace viper::ai
