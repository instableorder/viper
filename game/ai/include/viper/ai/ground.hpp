// Keeps an AI pilot off the ground. It sees every manoeuvre last, before the jet flies it, and
// knows nothing of what the pilot is about.
//
// Each time it works out the way out: the jet goes on for a moment as it does now, rolls upright,
// pulls as hard as it can and climbs away, over the terrain there is. Comes that closer to the
// ground than the floor, it takes the jet and flies just that, until there is room again to go
// straight on for a while.
#pragma once

#include <viper/fm/f16.hpp>
#include <viper/fm/table.hpp>
#include <viper/sim/vec.hpp>
#include <viper/world/components.hpp>
#include <viper/world/environment.hpp>

#include <filesystem>
#include <map>
#include <string>

namespace viper::flight {
struct Manoeuvre;
}

namespace viper::ai {

// data/ai/f16_pilot.csv, the keys that begin with ground_, and data/ai/f16_load.csv; SI units,
// angles in radians.
struct GroundData {
    double floor = 0.0;       // m above the ground
    double react = 0.0;       // s: how long the jet goes on before it does anything about it
    double room = 0.0;        // s: straight on for so long is room enough to give the jet back
    double look = 0.0;        // s: how far ahead
    double roll_rate = 0.0;   // rad/s
    double roll_start = 0.0;  // rad/s^2, to get there, also from rolling the other way
    double load_rate = 0.0;   // g/s
    double pull = 0.0;        // g, the most it asks for
    double share = 0.0;       // of the load the jet should give, to count on
    double climb = 0.0;       // rad, how steeply it leaves
    // g by dynamic pressure over weight, 1/m^2. Measured up to Mach 1.05: in a faster dive the jet
    // gives less, and the way out may come closer to the ground than the floor.
    fm::Table1 most_load;

    // Throws std::runtime_error naming the key or the file if something is missing.
    static GroundData load(const std::map<std::string, double>& pilot,
                           const std::filesystem::path& load_csv);
};

// The least height above the ground on the way out, m, if the jet first goes on for `wait`
// seconds with `acceleration`. `now`: what its instruments say.
[[nodiscard]] double clearance(const world::Kinematics& jet, const fm::FlightData& now,
                               const sim::Vec3& acceleration, double wait,
                               const world::Environment& env, const GroundData& d);

// Takes over `m` if it has to. `recovering`: whether it did the last time; returns whether it
// does now.
[[nodiscard]] bool keep_clear(bool recovering, flight::Manoeuvre& m, const world::Kinematics& jet,
                              const fm::FlightData& now, const world::Environment& env,
                              const GroundData& d);

}  // namespace viper::ai
