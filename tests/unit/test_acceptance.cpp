// M2 acceptance criteria that run in CI (Phase 1 plan, M2):
//  * 1,000 dummy entities at 400 Hz with mean tick under 0.5 ms, headless
//  * save at a random tick, load, run 10,000 ticks: identical state hashes
//  * a tunable changed from the console mid-run replays to the same hash
#include "test_harness.hpp"

#include <viper/core/pcg.hpp>
#include <viper/sim/console.hpp>
#include <viper/sim/replay.hpp>
#include <viper/sim/snapshot.hpp>
#include <viper/sim/world.hpp>
#include <viper/testbed/testbed.hpp>

#include <chrono>
#include <cstdio>
#include <memory>
#include <vector>

namespace sim = viper::sim;
namespace testbed = viper::testbed;

namespace {

constexpr std::uint64_t kSeed = 20261215;

std::unique_ptr<sim::World> make_world() {
    auto w = std::make_unique<sim::World>(kSeed);
    testbed::setup(*w, {.entities = 1000});
    return w;
}

std::unique_ptr<sim::World> make_empty_world() {
    auto w = std::make_unique<sim::World>(0);
    testbed::register_types(*w);
    return w;
}

}  // namespace

VIPER_TEST("M2: 1,000 entities at 400 Hz, mean tick under 0.5 ms") {
    auto w = make_world();
    w->run_until(400);            // warm up caches and allocations
    constexpr int kTicks = 4000;  // 10 sim seconds
    const auto t0 = std::chrono::steady_clock::now();
    w->run_until(w->tick() + kTicks);
    const double ms =
        std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    const double mean = ms / kTicks;
    std::printf("  mean tick %.4f ms over %d ticks, %zu entities\n", mean, kTicks,
                w->ecs().alive_count());
#if defined(NDEBUG)
    CHECK(mean < 0.5);
#endif
    CHECK(w->ecs().alive_count() == 1001U);  // 1,000 aircraft + the director
}

VIPER_TEST("M2: save at random ticks, load, 10,000 ticks match the uninterrupted run") {
    // Reference: one uninterrupted run, hashes every second.
    auto ref = make_world();
    std::vector<std::pair<sim::Tick, std::uint64_t>> ref_hashes;
    ref->set_hash_observer([&](sim::Tick t, std::uint64_t h) { ref_hashes.emplace_back(t, h); });
    constexpr sim::Tick kEnd = 8000 + 10000;
    ref->run_until(kEnd);

    viper::core::Pcg32 pick{kSeed, 99};
    for (int trial = 0; trial < 3; ++trial) {
        const sim::Tick save_at = 1 + pick.next_below(8000U);  // a "random" tick, reproducible
        auto a = make_world();
        a->run_until(save_at);
        const auto bytes = sim::save_snapshot(*a);
        a.reset();  // "quit"

        auto b = make_empty_world();
        const auto r = sim::load_snapshot(*b, bytes);
        CHECK(r.ok);
        std::size_t compared = 0;
        bool all_equal = true;
        b->set_hash_observer([&](sim::Tick t, std::uint64_t h) {
            for (const auto& [rt, rh] : ref_hashes) {
                if (rt == t) {
                    all_equal = all_equal && rh == h;
                    ++compared;
                }
            }
        });
        b->run_until(save_at + 10000);
        std::printf("  saved at tick %llu: %zu per-second hashes compared after load\n",
                    static_cast<unsigned long long>(save_at), compared);
        CHECK(compared >= 24U);
        CHECK(all_equal);
    }
}

VIPER_TEST("M2: a console tunable change mid-run replays to the same final hash") {
    auto live = make_world();
    sim::Console console{*live};
    sim::Recorder recorder{*live, "test"};
    live->run_until(1000);
    (void)console.execute("set testbed.climb_gain 0.05");
    live->run_until(2500);
    (void)console.execute("set testbed.speed_gain 2");
    CHECK(live->submit({live->tick() + 10, testbed::command::kPitch, 0, 0.3}));
    live->run_until(6000);
    const sim::Recording rec = recorder.finish();
    const std::uint64_t live_hash = live->state_hash();

    // Without the change the run ends elsewhere (the change matters).
    auto unchanged = make_world();
    unchanged->run_until(6000);
    CHECK(unchanged->state_hash() != live_hash);

    auto fresh = make_empty_world();
    const auto result = sim::replay(*fresh, rec);
    CHECK(result.ok);
    CHECK(result.final_hash == live_hash);
}
