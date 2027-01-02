// Keeps an AI pilot away from other aircraft. It sees a manoeuvre after the pilot and before the
// ground rule (ground.hpp), which has the last word.
//
// It looks a few seconds ahead, and if another aircraft will pass too near, it pulls away from
// where that will be, across its own path. What is too near grows with the closure, so that a
// wingman may sit beside a lead and nobody passes close by at speed.
#pragma once

#include <viper/ai/formation.hpp>
#include <viper/sim/vec.hpp>

#include <map>
#include <span>
#include <string>

namespace viper::flight {
struct Manoeuvre;
}

namespace viper::ai {

struct TrafficData {          // data/ai/f16_pilot.csv, the keys that begin with traffic_
    double look = 0.0;        // s ahead
    double near = 0.0;        // m, too near for anybody
    double by_closure = 0.0;  // s: so much more for each m/s of closure
    double most = 0.0;        // m, and no more than this
    double pull = 0.0;        // g, the most

    static TrafficData load(const std::map<std::string, double>& pilot);
};

// Takes over `m` if one of the `others` will pass too near; returns whether it did. `up`: the
// local vertical.
[[nodiscard]] bool keep_apart(flight::Manoeuvre& m, const Motion& me,
                              std::span<const Motion> others, const sim::Vec3& up,
                              const TrafficData& d);

}  // namespace viper::ai
