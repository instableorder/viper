// World, commands, tunables, console, snapshots and replay on the testbed.
#include "test_harness.hpp"

#include <viper/core/pcg.hpp>
#include <viper/sim/console.hpp>
#include <viper/sim/replay.hpp>
#include <viper/sim/snapshot.hpp>
#include <viper/sim/world.hpp>
#include <viper/testbed/testbed.hpp>

#include <cstdint>
#include <memory>
#include <vector>

namespace sim = viper::sim;
namespace testbed = viper::testbed;

namespace {

constexpr std::uint64_t kSeed = 0xC0FFEE;

std::unique_ptr<sim::World> make_world(std::uint32_t entities = 200) {
    auto w = std::make_unique<sim::World>(kSeed);
    testbed::setup(*w, {.entities = entities, .airframes = 400, .stocks = 500});
    return w;
}

std::unique_ptr<sim::World> make_empty_world() {
    auto w = std::make_unique<sim::World>(0);
    testbed::register_types(*w);
    return w;
}

}  // namespace

VIPER_TEST("world: rate groups run at 400, 100, 10 and 1 Hz, slow groups first") {
    sim::World w{1};
    std::vector<char> order;
    int counts[4] = {0, 0, 0, 0};
    w.add_system(sim::RateGroup::Physics, "p", [&](sim::World&) {
        ++counts[0];
        order.push_back('P');
    });
    w.add_system(sim::RateGroup::Systems, "s", [&](sim::World&) {
        ++counts[1];
        order.push_back('S');
    });
    w.add_system(sim::RateGroup::Tactical, "t", [&](sim::World&) {
        ++counts[2];
        order.push_back('T');
    });
    w.add_system(sim::RateGroup::Campaign, "c", [&](sim::World&) {
        ++counts[3];
        order.push_back('C');
    });
    w.run_until(400);
    CHECK(counts[0] == 400);
    CHECK(counts[1] == 100);
    CHECK(counts[2] == 10);
    CHECK(counts[3] == 1);
    CHECK(order.size() >= 4 && order[0] == 'C' && order[1] == 'T' && order[2] == 'S' &&
          order[3] == 'P');
}

VIPER_TEST("world: commands apply at their tick in submission order") {
    sim::World w{1};
    std::vector<std::pair<sim::Tick, double>> seen;
    constexpr sim::CommandType kType = sim::kFirstGameCommand;
    w.on_command(kType, [&](sim::World& world, const sim::Command& c) {
        seen.emplace_back(world.tick(), c.value);
    });
    CHECK(w.submit({5, kType, 0, 2.0}));
    CHECK(w.submit({3, kType, 0, 1.0}));
    CHECK(w.submit({5, kType, 0, 3.0}));
    CHECK(!w.submit({4, sim::kFirstGameCommand + 7, 0, 0.0}));  // no handler
    w.run_until(10);
    CHECK(!w.submit({2, kType, 0, 9.0}));  // in the past
    CHECK(seen.size() == 3);
    CHECK(seen[0] == std::make_pair(sim::Tick{3}, 1.0));
    CHECK(seen[1] == std::make_pair(sim::Tick{5}, 2.0));
    CHECK(seen[2] == std::make_pair(sim::Tick{5}, 3.0));
}

VIPER_TEST("world: random streams differ per consumer and are reproducible") {
    sim::World a{7};
    sim::World b{7};
    sim::World c{8};
    auto s1 = a.make_stream(100, 1);
    auto s2 = b.make_stream(100, 1);
    auto s3 = a.make_stream(101, 1);
    auto s4 = a.make_stream(100, 2);
    auto s5 = c.make_stream(100, 1);
    const std::uint32_t v1 = s1.next();
    CHECK(v1 == s2.next());
    CHECK(v1 != s3.next());
    CHECK(v1 != s4.next());
    CHECK(v1 != s5.next());
}

VIPER_TEST("tunables: set clamps, ignores NaN, reset restores the default") {
    sim::Tunables t;
    const auto h = t.add({"x.gain", 1.0, 0.0, 2.0, "", ""});
    t.set(h.index, 5.0);
    CHECK(t.get(h) == 2.0);
    t.set(h.index, std::numeric_limits<double>::quiet_NaN());
    CHECK(t.get(h) == 2.0);
    t.reset(h.index);
    CHECK(t.get(h) == 1.0);
    CHECK(t.find("x.gain").value_or(99) == 0U);
    CHECK(!t.find("y"));
}

VIPER_TEST("console: set goes through a command at the next tick") {
    auto w = make_world(10);
    sim::Console con{*w};
    w->run_until(100);
    const auto found = w->tunables().find("testbed.climb_gain");
    CHECK(found.has_value());
    const auto index = found.value_or(0);
    const auto out = con.execute("set testbed.climb_gain 0.5");
    CHECK(!out.empty() && out[0].find("at tick 100") != std::string::npos);
    CHECK(w->tunables().value(index) == 0.02);  // not yet: applies at tick 100
    w->step();
    CHECK(w->tunables().value(index) == 0.5);
    CHECK(!con.execute("set testbed.climb_gain abc").empty());
    CHECK(con.execute("bogus")[0].find("unknown command") != std::string::npos);
    CHECK(con.execute("list climb").size() == 1);
    CHECK(con.execute("get testbed.climb_gain")[0].find("testbed.climb_gain = 0.5") == 0);
    (void)con.execute("reset testbed.climb_gain");
    w->step();
    CHECK(w->tunables().value(index) == 0.02);
    CHECK(!con.complete("testbed.c").empty());
}

VIPER_TEST("snapshot: save and load reproduce the state hash and the future") {
    auto a = make_world();
    a->run_until(1234);
    const auto bytes = sim::save_snapshot(*a);
    auto b = make_empty_world();
    const auto r = sim::load_snapshot(*b, bytes);
    CHECK(r.ok);
    CHECK(b->tick() == 1234U);
    CHECK(b->state_hash() == a->state_hash());
    a->run_until(3000);
    b->run_until(3000);
    CHECK(a->state_hash() == b->state_hash());
    // Saving the loaded world gives the same bytes again.
    CHECK(sim::save_snapshot(*b) == sim::save_snapshot(*a));
}

VIPER_TEST("snapshot: pending commands are saved") {
    auto a = make_world(20);
    a->run_until(100);
    CHECK(a->submit({500, testbed::command::kThrottle, 0, 1.0}));
    const auto bytes = sim::save_snapshot(*a);
    auto b = make_empty_world();
    CHECK(sim::load_snapshot(*b, bytes).ok);
    CHECK(b->pending_commands().pending().size() == 1U);
    a->run_until(1200);
    b->run_until(1200);
    CHECK(a->state_hash() == b->state_hash());
}

VIPER_TEST("snapshot: corrupt, truncated and foreign files are rejected") {
    auto a = make_world(20);
    a->run_until(50);
    auto bytes = sim::save_snapshot(*a);
    {
        auto b = make_empty_world();
        auto bad = bytes;
        bad[bad.size() / 2] ^= 0x01U;
        const auto r = sim::load_snapshot(*b, bad);
        CHECK(!r.ok && r.error.find("integrity") != std::string::npos);
    }
    {
        auto b = make_empty_world();
        const auto r = sim::load_snapshot(*b, std::span{bytes}.first(bytes.size() / 2));
        CHECK(!r.ok);
    }
    {
        // A world set up without the testbed types cannot take this file.
        sim::World b{0};
        const auto r = sim::load_snapshot(b, bytes);
        CHECK(!r.ok && r.error.find("not registered") != std::string::npos);
    }
    {
        auto b = make_empty_world();
        const std::vector<std::uint8_t> junk(100, 0x42U);
        CHECK(!sim::load_snapshot(*b, junk).ok);
    }
}

VIPER_TEST("replay: a recording with commands and tunable changes replays bit for bit") {
    auto live = make_world();
    live->run_until(200);
    sim::Console con{*live};
    sim::Recorder rec{*live, "test", 2000};
    live->run_until(400);
    CHECK(live->submit({live->tick(), testbed::command::kThrottle, 0, 0.9}));
    live->run_until(1500);
    (void)con.execute("set testbed.speed_gain 1.25");
    live->run_until(2600);
    (void)con.execute("set testbed.jink_per_mille 400");
    live->run_until(4800);
    const sim::Recording recording = rec.finish();
    CHECK(recording.hashes.size() == 12U);    // seconds 1..12
    CHECK(recording.keyframes.size() == 2U);  // ticks 2000 and 4000
    CHECK(recording.commands.size() == 3U);

    // Through the file format.
    sim::Recording loaded;
    std::string error;
    CHECK(sim::load_recording(sim::save_recording(recording), loaded, error));

    auto fresh = make_empty_world();
    const auto result = sim::replay(*fresh, loaded);
    CHECK(result.ok);
    CHECK(result.hashes_checked == 12U);
    CHECK(result.final_hash == live->state_hash());

    // Seeking: start from the keyframe at tick 4000.
    auto seek = make_empty_world();
    const auto from_kf = sim::replay(*seek, loaded, 4100);
    CHECK(from_kf.ok);
    CHECK(from_kf.start_tick == 4000U);
    CHECK(from_kf.final_hash == live->state_hash());
}

VIPER_TEST("replay: a changed tunable is detected as divergence") {
    auto live = make_world(50);
    sim::Recorder rec{*live, "test"};
    live->run_until(2000);
    const sim::Recording recording = rec.finish();
    auto fresh = make_empty_world();
    sim::Recording tampered = recording;
    const auto climb_gain = fresh->tunables().find("testbed.climb_gain");
    CHECK(climb_gain.has_value());
    tampered.commands.push_back({800, sim::command_type::kSetTunable, climb_gain.value_or(0), 0.9});
    const auto result = sim::replay(*fresh, tampered);
    CHECK(!result.ok);
    CHECK(result.error.find("diverged at tick 1200") != std::string::npos);
}
