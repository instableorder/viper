// The World (DR-01, DR-02): one authoritative, deterministic sim state.
//
// It owns the registry, the detail-layer ECS, the tunables, the pending
// commands and the tick counter, and runs systems in four rate groups on a
// fixed 400 Hz tick. Everything that changes state happens inside step();
// rendering, audio and UI only read.
//
// Setup is code, state is data: systems, command handlers, component and
// record types and tunables are registered by setup code (the same code for
// a new world and for one about to load a snapshot), and only state goes into
// snapshots.
//
// One step():
//   1. apply the commands stamped with this tick, in submission order
//   2. run the due rate groups in kGroupOrder, systems in registration order
//   3. advance the tick; at every whole second compute and log the state hash
#pragma once

#include <viper/core/pcg.hpp>
#include <viper/sim/command.hpp>
#include <viper/sim/ecs.hpp>
#include <viper/sim/registry.hpp>
#include <viper/sim/tick.hpp>
#include <viper/sim/tunables.hpp>

#include <array>
#include <cstdint>
#include <functional>
#include <map>
#include <string>
#include <vector>

namespace viper::sim {

class World {
public:
    using System = std::function<void(World&)>;
    using CommandHandler = std::function<void(World&, const Command&)>;
    using Hook = std::function<void(World&)>;

    struct SystemEntry {
        std::string name;
        System fn;
    };

    explicit World(std::uint64_t seed);

    World(const World&) = delete;
    World& operator=(const World&) = delete;
    World(World&&) = delete;
    World& operator=(World&&) = delete;
    ~World() = default;

    [[nodiscard]] Ecs& ecs() noexcept { return ecs_; }
    [[nodiscard]] const Ecs& ecs() const noexcept { return ecs_; }
    [[nodiscard]] Registry& registry() noexcept { return registry_; }
    [[nodiscard]] const Registry& registry() const noexcept { return registry_; }
    [[nodiscard]] Tunables& tunables() noexcept { return tunables_; }
    [[nodiscard]] const Tunables& tunables() const noexcept { return tunables_; }

    // The next tick to run (= number of ticks run so far).
    [[nodiscard]] Tick tick() const noexcept { return tick_; }
    [[nodiscard]] std::uint64_t seed() const noexcept { return seed_; }

    // --- setup -------------------------------------------------------------
    void add_system(RateGroup group, std::string name, System fn);
    void on_command(CommandType type, CommandHandler handler);
    // Runs after a snapshot load, to rebuild derived components and caches.
    void on_loaded(Hook hook);

    [[nodiscard]] const std::vector<SystemEntry>& systems(RateGroup group) const {
        return systems_[static_cast<std::size_t>(group)];
    }

    // A random stream for one consumer (DR-02), seeded from the world seed, an
    // id (PersistentId, SimId or a constant) and a purpose tag, so adding a
    // draw in one system never shifts another. Store it in a saved component.
    [[nodiscard]] core::Pcg32 make_stream(std::uint64_t id, std::uint64_t purpose) const noexcept;

    // --- running -----------------------------------------------------------
    // Queue a command. Rejected (false) if it is for a tick that has already
    // run or no handler knows its type.
    bool submit(const Command& c);

    void step();
    void run_until(Tick end) {
        while (tick_ < end) {
            step();
        }
    }

    [[nodiscard]] const CommandQueue& pending_commands() const noexcept { return queue_; }

    // Observers see every applied command (for recording) and the state hash
    // at every whole sim second. They must not change the world.
    void set_command_observer(std::function<void(const Command&)> fn) {
        command_observer_ = std::move(fn);
    }
    void set_hash_observer(std::function<void(Tick, std::uint64_t)> fn) {
        hash_observer_ = std::move(fn);
    }

    // Hash of the sim state: tick, seed, registry, ECS (saved components) and
    // tunables. Pending commands are inputs, not state: they are saved in
    // snapshots but not hashed, so a replay that queues its recorded commands
    // up front hashes the same as the live run that submitted them late.
    [[nodiscard]] std::uint64_t state_hash() const;

    // --- snapshot support (snapshot.cpp) -------------------------------------
    void restore_clock(Tick tick, std::uint64_t seed) noexcept {
        tick_ = tick;
        seed_ = seed;
    }
    [[nodiscard]] CommandQueue& mutable_queue() noexcept { return queue_; }
    void run_loaded_hooks();

private:
    void apply(const Command& c);

    std::uint64_t seed_;
    Tick tick_ = 0;
    Ecs ecs_;
    Registry registry_;
    Tunables tunables_;
    CommandQueue queue_;
    std::array<std::vector<SystemEntry>, 4> systems_;
    std::map<CommandType, CommandHandler> handlers_;  // ordered (DR-02)
    std::vector<Hook> loaded_hooks_;
    std::vector<Command> due_;  // scratch
    std::function<void(const Command&)> command_observer_;
    std::function<void(Tick, std::uint64_t)> hash_observer_;
};

}  // namespace viper::sim
