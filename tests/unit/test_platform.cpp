#include "test_harness.hpp"

#include <viper/platform/platform.hpp>
#include <viper/platform/sim_thread.hpp>

#include <cstdint>
#include <mutex>
#include <vector>

using viper::platform::FixedStepClock;

VIPER_TEST("fixed-step clock runs 400 ticks per wall second at any frame rate") {
    for (const std::uint64_t frame_ns :
         {1'000'000ULL, 6'944'444ULL, 16'666'667ULL, 33'333'333ULL}) {
        FixedStepClock clock;
        std::uint64_t ticks = 0;
        std::uint64_t elapsed = 0;
        while (elapsed + frame_ns <= 10'000'000'000ULL) {
            ticks += clock.advance(frame_ns).ticks;
            elapsed += frame_ns;
        }
        // Whole ticks owed by the wall time elapsed; the rest stays in the accumulator.
        CHECK(ticks == elapsed / 2'500'000ULL);
        CHECK(clock.total_dropped() == 0);
    }
}

VIPER_TEST("fixed-step clock gives alpha in [0, 1) and drops ticks past the cap") {
    FixedStepClock clock{2'500'000, 200};
    const auto a = clock.advance(3'750'000);
    CHECK(a.ticks == 1);
    CHECK(a.alpha == 0.5);
    const auto b = clock.advance(1'000'000'000);  // a one-second hitch
    CHECK(b.ticks == 200);
    CHECK(b.dropped == 200);
    CHECK(b.alpha >= 0.0 && b.alpha < 1.0);
}

VIPER_TEST("fixed-step clock pause and time scale") {
    FixedStepClock clock;
    clock.set_paused(true);
    CHECK(clock.advance(100'000'000).ticks == 0);
    clock.set_paused(false);
    clock.set_time_scale(4.0);
    CHECK(clock.advance(10'000'000).ticks == 16);
    clock.set_time_scale(0.25);
    std::uint64_t ticks = 0;
    for (int i = 0; i < 400; ++i) {
        ticks += clock.advance(2'500'000).ticks;
    }
    CHECK(ticks == 100);
}

VIPER_TEST("timing summary: mean, p99, max") {
    std::vector<double> samples;
    for (int i = 1; i <= 100; ++i) {
        samples.push_back(static_cast<double>(i));
    }
    const auto s = viper::platform::summarize(samples);
    CHECK(s.count == 100);
    CHECK(s.mean_ms == 50.5);
    CHECK(s.p99_ms == 100.0);
    CHECK(s.max_ms == 100.0);
}

VIPER_TEST("fixed-step clock: time to the next tick and alpha between advances") {
    FixedStepClock clock;
    (void)clock.advance(1'000'000);
    CHECK(clock.wall_ns_to_next_tick() == 1'500'000);
    CHECK(clock.alpha_after(0) == 0.4);
    CHECK(clock.alpha_after(750'000) == 0.7);
    CHECK(clock.alpha_after(10'000'000) == 1.0);  // clamped: the sim is behind
    clock.set_time_scale(2.0);
    CHECK(clock.wall_ns_to_next_tick() == 750'000);
    clock.set_paused(true);
    CHECK(clock.wall_ns_to_next_tick() == ~std::uint64_t{0});
    CHECK(clock.alpha_after(10'000'000) == 0.4);
}

VIPER_TEST("sim thread ticks in real time, wakes while paused, and stops") {
    std::uint64_t ticks = 0;
    std::uint64_t wakes = 0;
    viper::platform::SimThread thread{[&](const viper::platform::SimThread::Wake& w) {
        ticks += w.ticks;
        ++wakes;
    }};
    thread.start();
    viper::platform::sleep_for_ns(200'000'000);
    {
        const std::scoped_lock lock{thread.mutex()};
        // 80 ticks are owed after 200 ms. Loose bounds: CI machines are busy.
        CHECK(ticks >= 40 && ticks <= 100);
        CHECK(wakes >= 20);
        thread.clock().set_paused(true);
        ticks = 0;
        wakes = 0;
    }
    viper::platform::sleep_for_ns(50'000'000);
    thread.stop();
    CHECK(!thread.running());
    CHECK(ticks == 0);
    CHECK(wakes >= 5);  // input is still read while paused
}

VIPER_TEST("sleep_until_ns does not return early") {
    const std::uint64_t deadline = viper::platform::monotonic_ns() + 3'000'000;
    viper::platform::sleep_until_ns(deadline);
    CHECK(viper::platform::monotonic_ns() >= deadline);
    viper::platform::sleep_until_ns(0);  // past: returns at once
}
