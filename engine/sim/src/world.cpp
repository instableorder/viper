#include <viper/core/log.hpp>
#include <viper/core/profile.hpp>
#include <viper/sim/world.hpp>

namespace viper::sim {

namespace {

// SplitMix64 finaliser: decorrelates seeds that differ in few bits.
constexpr std::uint64_t mix64(std::uint64_t x) noexcept {
    x += 0x9E3779B97F4A7C15ULL;
    x = (x ^ (x >> 30U)) * 0xBF58476D1CE4E5B9ULL;
    x = (x ^ (x >> 27U)) * 0x94D049BB133111EBULL;
    return x ^ (x >> 31U);
}

}  // namespace

World::World(std::uint64_t seed) : seed_(seed) {
    on_command(command_type::kSetTunable,
               [](World& w, const Command& c) { w.tunables_.set(c.target, c.value); });
    on_command(command_type::kResetTunable,
               [](World& w, const Command& c) { w.tunables_.reset(c.target); });
}

void World::add_system(RateGroup group, std::string name, System fn) {
    systems_[static_cast<std::size_t>(group)].push_back({std::move(name), std::move(fn)});
}

void World::on_command(CommandType type, CommandHandler handler) {
    handlers_.insert_or_assign(type, std::move(handler));
}

void World::on_loaded(Hook hook) {
    loaded_hooks_.push_back(std::move(hook));
}

void World::run_loaded_hooks() {
    for (const Hook& h : loaded_hooks_) {
        h(*this);
    }
}

core::Pcg32 World::make_stream(std::uint64_t id, std::uint64_t purpose) const noexcept {
    const std::uint64_t s = mix64(seed_ ^ mix64(id ^ mix64(purpose)));
    const std::uint64_t stream = mix64(id + 0x632BE59BD9B4E019ULL * purpose);
    return core::Pcg32{s, stream};
}

bool World::submit(const Command& c) {
    if (!handlers_.contains(c.type)) {
        VIPER_LOG_WARN("sim", "command type {} has no handler; dropped", c.type);
        return false;
    }
    if (!queue_.push(c, tick_)) {
        VIPER_LOG_WARN("sim", "command type {} for tick {} is in the past (now {}); dropped",
                       c.type, c.tick, tick_);
        return false;
    }
    return true;
}

void World::apply(const Command& c) {
    if (command_observer_) {
        command_observer_(c);
    }
    if (const auto it = handlers_.find(c.type); it != handlers_.end()) {
        it->second(*this, c);
    }
}

void World::step() {
    VIPER_PROFILE_ZONE("sim.step");
    core::Logger::instance().set_sim_tick(tick_);

    due_.clear();
    queue_.take_due(tick_, due_);
    for (const Command& c : due_) {
        apply(c);
    }

    for (const RateGroup g : kGroupOrder) {
        if (!is_due(tick_, g)) {
            continue;
        }
        for (const SystemEntry& s : systems_[static_cast<std::size_t>(g)]) {
            s.fn(*this);
        }
    }

    ++tick_;
    if (tick_ % kBaseRateHz == 0) {
        const std::uint64_t h = state_hash();
        VIPER_LOG_DEBUG("sim.hash", "{} {:016x}", tick_, h);
        if (hash_observer_) {
            hash_observer_(tick_, h);
        }
    }
}

std::uint64_t World::state_hash() const {
    VIPER_PROFILE_ZONE("sim.state_hash");
    core::StateHasher h;
    h.add(tick_);
    h.add(seed_);
    registry_.hash_into(h);
    ecs_.hash_into(h);
    tunables_.hash_into(h);
    return h.value();
}

}  // namespace viper::sim
