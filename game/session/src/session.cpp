#include <viper/core/binary_io.hpp>
#include <viper/core/log.hpp>
#include <viper/flight/stores_control.hpp>
#include <viper/session/session.hpp>
#include <viper/world/components.hpp>

#include <algorithm>
#include <charconv>
#include <exception>
#include <format>
#include <string_view>

namespace viper::session {

namespace {

// The world components and commands exist before any module that creates
// entities with them: member initialisers run in declaration order, so this
// runs first, from the environment's initialiser.
world::Environment make_environment(sim::World& world, const sim::Ground* ground) {
    world::register_components(world.ecs());
    world::register_commands(world);
    world::Environment env;
    env.set_ground(ground);
    return env;
}

bool parse_count(std::string_view s, std::uint32_t& out) {
    const auto [ptr, ec] = std::from_chars(s.data(), s.data() + s.size(), out);
    return ec == std::errc{} && ptr == s.data() + s.size();
}

}  // namespace

Session::Session(sim::World& world, const std::filesystem::path& data, const sim::Ground* ground,
                 std::span<const flight::StoreWeapon> replace)
    : environment(make_environment(world, ground)),
      library(data / "weapons"),
      flight(world, data, environment),
      decoys(world, environment, data / "world"),
      seekers(world, environment, library),
      support(world, environment, library),
      threat_feed(world, environment, library, data / "world"),
      guidance(world, environment, library),
      munitions(world, environment, library),
      fuze(world, environment, library, munitions) {
    flight.arm(world, library, &events, replace);
    guidance.set_event_sink(&events);
    munitions.set_event_sink(&events);
    fuze.set_event_sink(&events);
    // The fingerprint the world's snapshots carry (load_snapshot refuses a
    // different library). A world about to load a snapshot gets the
    // snapshot's own.
    weapons::ensure_weapons_data(world.ecs(), library);
}

std::vector<sim::EntityPose> Session::entities(const sim::World& world) const {
    std::vector<sim::EntityPose> poses = flight.entities(world);
    weapons::collect_munitions(world, poses);
    world::collect_decoys(world, poses);
    std::ranges::sort(poses, {}, &sim::EntityPose::id);
    return poses;
}

sim::Published<flight::JetView> Session::published(const sim::World& world) {
    sim::Published<flight::JetView> p{entities(world), flight.view(world), {}};
    const sim::Ecs& ecs = world.ecs();
    ecs.each<flight::StoresControl>([&](sim::Entity e, const flight::StoresControl&) {
        const std::span<const threats::Threat> list = threat_feed.threats(ecs.sim_id(e));
        const std::size_t n = std::min(list.size(), p.player.threats.size());
        std::copy_n(list.begin(), n, p.player.threats.begin());
        p.player.threat_count = static_cast<std::uint8_t>(n);
    });
    drain_events(world, p.events);
    return p;
}

void Session::drain_events(const sim::World& world, std::vector<sim::PresentationEvent>& out) {
    events.drain(world.tick(), out);
    if (events.dropped() != dropped_logged_) {
        VIPER_LOG_WARN("session", "the event buffer overflowed: {} events lost so far",
                       events.dropped());
        dropped_logged_ = events.dropped();
    }
}

sim::LoadResult Session::load_snapshot(sim::World& world, std::span<const std::uint8_t> bytes) {
    sim::LoadResult r = weapons::load_snapshot_checked(world, bytes, library);
    if (r.ok) {
        events.clear();
        threat_feed.rebuild(world);
    }
    return r;
}

sim::LoadResult Session::load_snapshot_file(sim::World& world, const std::filesystem::path& path) {
    std::vector<std::uint8_t> bytes;
    if (!core::read_file(path, bytes)) {
        return {.ok = false, .error = std::format("cannot read {}", path.string()), .warnings = {}};
    }
    return load_snapshot(world, bytes);
}

void Session::add_console_commands(sim::Console& console, sim::World& world) {
    console.add_command(
        "arm", "arm on|off: master arm",
        [&world](std::span<const std::string_view> args, sim::Console::Output& out) {
            if (args.size() != 1 || (args[0] != "on" && args[0] != "off")) {
                out.emplace_back("usage: arm on|off");
                return;
            }
            const bool on = args[0] == "on";
            (void)world.submit({world.tick(), flight::command::kMasterArm, 0, on ? 1.0 : 0.0});
            out.push_back(std::format("master arm {} at tick {}", on ? "on" : "off", world.tick()));
        });
    console.add_command(
        "station", "station N|next: select station 1 to 9, or the next one with the same store",
        [&world](std::span<const std::string_view> args, sim::Console::Output& out) {
            std::uint32_t n = 0;
            const bool next = args.size() == 1 && args[0] == "next";
            if (args.size() != 1 || (!next && (!parse_count(args[0], n) || n < 1 || n > 9))) {
                out.emplace_back("usage: station N|next (N is 1 to 9)");
                return;
            }
            (void)world.submit({world.tick(), flight::command::kSelectStation,
                                next ? flight::kNoStation : n - 1, 0.0});
            out.push_back(std::format("station {} at tick {}", args[0], world.tick()));
        });
    console.add_command(
        "release",
        "release [COUNT]|up: press the trigger (COUNT stores as one ripple, at most 9) or let "
        "it go. A ripple needs the trigger held: send `release up` after the last store is out.",
        [&world](std::span<const std::string_view> args, sim::Console::Output& out) {
            std::uint32_t count = 0;
            const bool up = args.size() == 1 && args[0] == "up";
            if (args.size() > 1 || (args.size() == 1 && !up && !parse_count(args[0], count))) {
                out.emplace_back("usage: release [COUNT]|up");
                return;
            }
            (void)world.submit(
                {world.tick(), flight::command::kRelease, up ? 0 : count, up ? 0.0 : 1.0});
            out.push_back(
                std::format("release {} at tick {}", up ? "up" : "pressed", world.tick()));
        });
}

void weapons_reload(const std::filesystem::path& data, const weapons::WeaponLibrary* running,
                    sim::Console::Output& out) {
    try {
        const weapons::WeaponLibrary fresh(data / "weapons");
        out.push_back(std::format("weapons.reload: {} weapons, fingerprint {:016x}", fresh.size(),
                                  fresh.fingerprint()));
        if (running == nullptr) {
            out.emplace_back("this world has no weapon library: nothing to compare or restart");
        } else if (running->fingerprint() == fresh.fingerprint()) {
            out.emplace_back("the running world already has exactly this library");
        } else {
            out.push_back(std::format(
                "the running world keeps its library (fingerprint {:016x}): snapshots and "
                "recordings carry it, so restart to use the new data",
                running->fingerprint()));
        }
    } catch (const std::exception& e) {
        out.push_back(std::format("weapons.reload failed: {}", e.what()));
    }
}

}  // namespace viper::session
