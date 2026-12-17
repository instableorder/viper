// The sim on its own thread, paced in real time and decoupled from the frame
// rate (DR-02 pacing; M6 input latency). The thread wakes when the next tick is
// owed, or at least every poll period, and calls the body with the number of
// ticks to run. The body reads the input devices and steps the world; with
// one wake per tick at 400 Hz an input event waits at most one tick (2.5 ms)
// before a tick consumes it, whatever the monitor's refresh rate.
//
// One mutex guards everything the body touches. The body runs with it held;
// the render thread takes it to read the presentation state, run console
// commands or draw debug UI that looks at the world, and must hold it only
// briefly (never across a present or a vsync wait).
#pragma once

#include <viper/platform/platform.hpp>

#include <atomic>
#include <cstdint>
#include <functional>
#include <mutex>
#include <thread>

namespace viper::platform {

class SimThread {
public:
    struct Wake {
        std::uint32_t ticks = 0;    // ticks owed now (0 while paused or on a poll-only wake)
        std::uint64_t dropped = 0;  // ticks skipped because the thread fell behind
        std::uint64_t now_ns = 0;   // monotonic_ns() at this wake
    };
    // Runs on the sim thread with mutex() held.
    using Body = std::function<void(const Wake&)>;

    struct Options {
        std::uint64_t tick_ns = 2'500'000;
        std::uint32_t max_ticks = 200;      // per wake; the rest is dropped (see FixedStepClock)
        std::uint64_t poll_ns = 2'500'000;  // longest sleep, also while paused
        const char* name = "viper-sim";
    };

    // Wake-up timing, for the overlay: how late the thread woke past its
    // deadline (OS timer and scheduling jitter).
    struct Stats {
        std::uint64_t wakes = 0;
        std::uint64_t max_late_ns = 0;
        std::uint64_t sum_late_ns = 0;
    };

    explicit SimThread(Body body, Options options);
    explicit SimThread(Body body) : SimThread(std::move(body), Options{}) {}
    SimThread(const SimThread&) = delete;
    SimThread& operator=(const SimThread&) = delete;
    SimThread(SimThread&&) = delete;
    SimThread& operator=(SimThread&&) = delete;
    ~SimThread();

    // Starts the thread (no-op if running). Call without the mutex held.
    void start();
    // Stops and joins the thread (no-op if not running). Call without the mutex held.
    void stop();
    [[nodiscard]] bool running() const noexcept { return thread_.joinable(); }

    [[nodiscard]] std::mutex& mutex() noexcept { return mutex_; }

    // --- with mutex() held ---
    [[nodiscard]] FixedStepClock& clock() noexcept { return clock_; }
    [[nodiscard]] const FixedStepClock& clock() const noexcept { return clock_; }
    // Render interpolation factor at now_ns, between the last two ticks.
    [[nodiscard]] double alpha(std::uint64_t now_ns) const noexcept;
    // Ticks past the newest one at wall time t_ns (may be in the future;
    // not clamped).
    [[nodiscard]] double ticks_after(std::uint64_t t_ns) const noexcept;
    // Returns the stats since the last call and starts a new window.
    [[nodiscard]] Stats take_stats() noexcept;

private:
    void run();

    Body body_;
    Options options_;
    std::mutex mutex_;
    FixedStepClock clock_;
    std::uint64_t last_advance_ns_ = 0;
    Stats stats_;
    std::atomic<bool> stop_{false};
    std::thread thread_;
};

}  // namespace viper::platform
