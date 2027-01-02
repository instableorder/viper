// W06 P2: the Session owns the weapon library and the event buffer, arms every
// world, publishes poses and events, and refuses a snapshot of other weapons
// or of a build before the stores' controls. Plus the console commands for the
// stores, the weapons.reload report and the default release bindings.
#include "test_harness.hpp"

#include <viper/flight/flight.hpp>
#include <viper/input/bindings.hpp>
#include <viper/session/session.hpp>
#include <viper/sim/components.hpp>
#include <viper/sim/console.hpp>
#include <viper/sim/presentation.hpp>
#include <viper/sim/snapshot.hpp>
#include <viper/sim/world.hpp>
#include <viper/weapons/library.hpp>
#include <viper/world/ids.hpp>

#include <algorithm>
#include <array>
#include <filesystem>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

using namespace viper;
namespace fl = viper::flight;
namespace wp = viper::weapons;
using fm::Store;

namespace {

std::filesystem::path data_dir() {
    return std::filesystem::path(VIPER_DATA_DIR);
}

bool has(const std::string& text, const char* part) {
    return text.find(part) != std::string::npos;
}

// MERLIN launches test_round here (the data gives it no weapon yet).
// PilotControls as it was before the stores' actions (17 held, version 1).
struct OldPilotControls {
    static constexpr sim::ComponentId kComponentId = world::component::kPilotControls;
    static constexpr std::string_view kComponentName = "flight.PilotControls";
    static constexpr sim::Persistence kPersistence = sim::Persistence::Saved;
    static constexpr std::uint32_t kVersion = 1;
    std::array<std::uint8_t, 17> held{};
    template <typename S, typename V>
    static void fields(S& s, V&& v) {
        v("held", s.held);
    }
};

const std::array<fl::StoreWeapon, 1> kReplace{{{Store::kMerlin, "test_round"}}};

struct Flying {
    sim::World world{0x5E55};
    session::Session session{world, data_dir(), nullptr, kReplace};

    Flying() {
        fl::Spawn spawn;
        spawn.loadout = {Store::kMerlin, Store::kNone, Store::kNone, Store::kNone,  Store::kNone,
                         Store::kNone,   Store::kNone, Store::kNone, Store::kMerlin};
        spawn.lat_deg = 36.5;
        spawn.lon_deg = -115.5;
        spawn.altitude = 3000.0;
        spawn.tas = 200.0;
        session.flight.populate(world, spawn);
    }
    void send(sim::CommandType type, std::uint32_t target, double value) {
        CHECK(world.submit({world.tick(), type, target, value}));
    }
    void step(sim::Tick n) { world.run_until(world.tick() + n); }
    // Arm, select the left tip, press and step once: a release on this tick.
    void release_left_tip() {
        send(fl::command::kMasterArm, 0, 1.0);
        send(fl::command::kSelectStation, 0, 0.0);
        send(fl::command::kRelease, 0, 1.0);
        step(1);
    }
};

}  // namespace

VIPER_TEST("session: a release publishes its Launch once and the round is in the entity list") {
    Flying f;
    f.step(10);
    {
        const auto p = f.session.published(f.world);
        CHECK(p.events.empty());
        CHECK(p.entities.size() == 1 && p.entities[0].kind == fl::kind::kF16);
    }
    f.release_left_tip();
    const auto p = f.session.published(f.world);
    const std::uint16_t type = f.session.library.find("test_round").value_or(65535);
    // One Launch, stamped for the tick it shows in, from the round's entity.
    CHECK(p.events.size() == 1);
    if (!p.events.empty()) {
        CHECK(p.events[0].kind == sim::EventKind::Launch);
        CHECK(p.events[0].tick == f.world.tick());
        CHECK(p.events[0].source_kind == world::kind::kMunitionBase + type);
    }
    // The jet and the round, sorted by id; the round is kind 100 + type.
    CHECK(p.entities.size() == 2);
    CHECK(std::ranges::is_sorted(p.entities, {}, &sim::EntityPose::id));
    const auto round =
        std::ranges::find(p.entities, world::kind::kMunitionBase + type, &sim::EntityPose::kind);
    CHECK(round != p.entities.end());
    if (round != p.entities.end() && !p.events.empty()) {
        CHECK(round->id == p.events[0].entity);
        CHECK(round->visual.speed > 0.0);  // stepped in its spawn tick
    }
    // Drained once: the next ticks publish none (the round flies on, silently).
    for (int i = 0; i < 5; ++i) {
        f.step(1);
        CHECK(f.session.published(f.world).events.empty());
    }
    CHECK(f.session.events.size() == 0 && f.session.events.dropped() == 0);
}

VIPER_TEST("session: a load clears the pending events, a refused load keeps them") {
    Flying f;
    f.step(10);
    const std::vector<std::uint8_t> bytes = sim::save_snapshot(f.world);
    f.release_left_tip();
    CHECK(f.session.events.size() == 1);  // not drained yet

    // A refusal (corrupt trailer): world and buffer as they were.
    std::vector<std::uint8_t> bad = bytes;
    bad.back() ^= 0xff;
    const std::uint64_t hash = f.world.state_hash();
    CHECK(!f.session.load_snapshot(f.world, bad).ok);
    CHECK(f.world.state_hash() == hash && f.session.events.size() == 1);

    CHECK(f.session.load_snapshot(f.world, bytes).ok);
    CHECK(f.session.events.size() == 0);
    CHECK(f.world.tick() == 10);
    // clear_events is the restart's.
    f.release_left_tip();
    CHECK(f.session.events.size() == 1);
    f.session.clear_events();
    CHECK(f.session.events.size() == 0);
}

VIPER_TEST("session: a snapshot of other weapons, or of a build before the stores, is refused") {
    Flying a;
    a.step(10);
    // Another weapon library: the snapshot carries a different fingerprint.
    a.world.ecs().each<wp::WeaponsData>(
        [](sim::Entity, wp::WeaponsData& d) { d.fingerprint ^= 1; });
    const std::vector<std::uint8_t> other = sim::save_snapshot(a.world);
    Flying b;
    const std::uint64_t hash = b.world.state_hash();
    const sim::LoadResult r = b.session.load_snapshot(b.world, other);
    CHECK(!r.ok && has(r.error, "different weapon library"));
    CHECK(b.world.state_hash() == hash);  // the world is as it was
    // Plain load_snapshot would have accepted it: the session's is the checked one.

    // Before the stores' controls PilotControls had 17 held actions, version 1:
    // a world with that component saved says so, not "truncated".
    sim::World old{1};
    sim::register_engine_components(old.ecs());
    old.ecs().register_component<OldPilotControls>();
    (void)old.ecs().create<OldPilotControls>();
    const std::vector<std::uint8_t> pre = sim::save_snapshot(old);
    const sim::LoadResult r2 = b.session.load_snapshot(b.world, pre);
    CHECK(!r2.ok);
    CHECK(has(r2.error, "flight.PilotControls") && has(r2.error, "saved version 1") &&
          has(r2.error, "version 2"));
    CHECK(b.world.state_hash() == hash);
}

VIPER_TEST("session: setup that cannot work throws instead of launching nothing") {
    // A store -> weapon override for no store, or one past the last, or an unknown weapon.
    for (const Store bad : {Store::kNone, static_cast<Store>(fm::kStoreKinds)}) {
        sim::World w{1};
        const std::array<fl::StoreWeapon, 1> replace{{{bad, "test_round"}}};
        bool threw = false;
        try {
            session::Session s{w, data_dir(), nullptr, replace};
        } catch (const std::invalid_argument& e) {
            threw = has(e.what(), "not a store kind");
        }
        CHECK(threw);
    }
    {
        sim::World w{1};
        const std::array<fl::StoreWeapon, 1> replace{{{Store::kMerlin, "no_such_weapon"}}};
        bool threw = false;
        try {
            session::Session s{w, data_dir(), nullptr, replace};
        } catch (const std::runtime_error& e) {
            threw = has(e.what(), "no_such_weapon");
        }
        CHECK(threw);
    }
    {
        // No data/weapons: the session fails at construction, naming the path.
        sim::World w{1};
        const std::filesystem::path none = std::filesystem::temp_directory_path() / "viper_no_data";
        bool threw = false;
        try {
            session::Session s{w, none, nullptr};
        } catch (const std::runtime_error& e) {
            threw = has(e.what(), "weapons");
        }
        CHECK(threw);
    }
}

VIPER_TEST("session: the console commands for the stores press the same commands") {
    Flying f;
    sim::Console console{f.world};
    f.session.add_console_commands(console, f.world);
    f.step(10);
    CHECK(has(console.execute("release").front(), "pressed"));  // safe: refused below
    f.step(1);
    CHECK(f.session.flight.view(f.world).refusal == fl::refusal::kSafe);
    (void)console.execute("release up");
    (void)console.execute("arm on");
    (void)console.execute("station 9");
    f.step(1);
    CHECK(f.session.flight.view(f.world).master_arm);
    CHECK(f.session.flight.view(f.world).selected_station == 8);
    (void)console.execute("station next");
    f.step(1);
    CHECK(f.session.flight.view(f.world).selected_station == 0);  // the other tip
    (void)console.execute("release");
    f.step(1);
    CHECK(f.session.flight.view(f.world).refusal == fl::refusal::kNone);
    CHECK(f.session.flight.view(f.world).stores[0] == Store::kNone);
    // Bad arguments are told, and send nothing.
    CHECK(has(console.execute("station 0").front(), "usage"));
    CHECK(has(console.execute("station 10").front(), "usage"));
    CHECK(has(console.execute("arm maybe").front(), "usage"));
    CHECK(has(console.execute("release soon").front(), "usage"));
}

VIPER_TEST("session: weapons.reload compares and swaps nothing") {
    const wp::WeaponLibrary running{data_dir() / "weapons"};
    sim::Console::Output same;
    session::weapons_reload(data_dir(), &running, same);
    CHECK(same.size() == 2 && has(same[0], "weapons.reload: ") && has(same[1], "exactly this"));
    sim::Console::Output none;
    session::weapons_reload(data_dir(), nullptr, none);
    CHECK(none.size() == 2 && has(none[1], "no weapon library"));
    sim::Console::Output missing;
    session::weapons_reload(std::filesystem::temp_directory_path() / "viper_no_data", &running,
                            missing);
    CHECK(missing.size() == 1 && has(missing[0], "weapons.reload failed"));
}

VIPER_TEST("session: a bindings file from before the stores gets the newer keys") {
    const auto parse = [](const char* text) {
        input::Bindings b;
        std::vector<input::ParseError> errors;
        CHECK(input::parse_bindings(text, b, errors));
        return b;
    };
    const auto action_count = [](const input::Bindings& b, const char* action) {
        return std::ranges::count(b.buttons, std::string_view{action},
                                  &input::ButtonBinding::action);
    };
    // An old file: a gear key and nothing about stores and steerpoints.
    input::Bindings old = parse("button gear_toggle keyboard key=G\n");
    CHECK(fl::add_missing_default_bindings(old) == 7);
    CHECK(action_count(old, "steerpoint_next") == 1 &&
          action_count(old, "steerpoint_previous") == 1 &&
          action_count(old, "ded_steerpoint") == 1 && action_count(old, "view_chase") == 1);
    CHECK(action_count(old, "master_arm_toggle") == 1 && action_count(old, "station_next") == 1 &&
          action_count(old, "weapon_release") == 1);
    CHECK(action_count(old, "gear_toggle") == 1);       // what the pilot had is untouched
    CHECK(fl::add_missing_default_bindings(old) == 0);  // nothing left to add

    // The pilot put Space on the speed brake: release stays unbound, nothing is taken over.
    input::Bindings busy = parse("button speedbrake_toggle keyboard key=Space\n");
    CHECK(fl::add_missing_default_bindings(busy) == 6);
    CHECK(action_count(busy, "weapon_release") == 0);
    // A release already bound (a button on the stick, say) is left alone.
    input::Bindings own = parse(
        "device stick vid=0x4098 pid=0xbeaa instance=0 name=\"S\"\n"
        "button weapon_release stick button=5\n");
    CHECK(fl::add_missing_default_bindings(own) == 6);
    CHECK(action_count(own, "weapon_release") == 1);
}
