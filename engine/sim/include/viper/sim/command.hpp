// Commands (DR-02): the only way input changes the world.
//
// HOTAS, keyboard, the tuning console, scripts and later network peers all
// produce commands stamped with the tick they apply to. The command log plus
// the initial snapshot reproduces any run.
//
// A command is four plain values so it serialises trivially; its meaning is
// given by its type. Engine types are below kFirstGameCommand; game code
// registers handlers for its own types (World::on_command).
#pragma once

#include <viper/core/binary_io.hpp>
#include <viper/core/hash.hpp>
#include <viper/sim/tick.hpp>

#include <cstdint>
#include <vector>

namespace viper::sim {

using CommandType = std::uint16_t;

namespace command_type {
inline constexpr CommandType kSetTunable = 1;    // target = tunable index, value = new value
inline constexpr CommandType kResetTunable = 2;  // target = tunable index
}  // namespace command_type

inline constexpr CommandType kFirstGameCommand = 1024;

struct Command {
    Tick tick = 0;
    CommandType type = 0;
    std::uint32_t target = 0;
    double value = 0.0;

    friend bool operator==(const Command&, const Command&) = default;
};

inline void hash_command(core::StateHasher& h, const Command& c) {
    h.add(c.tick);
    h.add(c.type);
    h.add(c.target);
    h.add(c.value);
}

inline void write_command(core::ByteWriter& w, const Command& c) {
    w.put(c.tick);
    w.put(c.type);
    w.put(c.target);
    w.put(c.value);
}

inline Command read_command(core::ByteReader& r) {
    Command c;
    c.tick = r.get<std::uint64_t>();
    c.type = r.get<std::uint16_t>();
    c.target = r.get<std::uint32_t>();
    c.value = r.get<double>();
    return c;
}

// Pending commands, kept in (tick, submission order). Commands for the same
// tick apply in the order they were submitted.
class CommandQueue {
public:
    // Returns false if the command is for a tick that has already run.
    bool push(const Command& c, Tick current_tick);

    // Remove and return every command stamped with `tick`, in order.
    void take_due(Tick tick, std::vector<Command>& out);

    [[nodiscard]] const std::vector<Command>& pending() const noexcept { return pending_; }
    [[nodiscard]] bool empty() const noexcept { return pending_.empty(); }
    void clear() noexcept { pending_.clear(); }

private:
    std::vector<Command> pending_;  // sorted by tick, stable within a tick
};

}  // namespace viper::sim
