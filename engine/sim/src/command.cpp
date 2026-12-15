#include <viper/sim/command.hpp>

#include <algorithm>

namespace viper::sim {

bool CommandQueue::push(const Command& c, Tick current_tick) {
    if (c.tick < current_tick) {
        return false;
    }
    // Insert after every command with tick <= c.tick: stable within a tick.
    const auto it = std::upper_bound(pending_.begin(), pending_.end(), c.tick,
                                     [](Tick t, const Command& p) { return t < p.tick; });
    pending_.insert(it, c);
    return true;
}

void CommandQueue::take_due(Tick tick, std::vector<Command>& out) {
    auto end = pending_.begin();
    while (end != pending_.end() && end->tick <= tick) {
        ++end;
    }
    out.insert(out.end(), pending_.begin(), end);
    pending_.erase(pending_.begin(), end);
}

}  // namespace viper::sim
