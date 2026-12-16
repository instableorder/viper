#include <viper/platform/sim_thread.hpp>

#include <algorithm>
#include <utility>

#if defined(_WIN32)
#ifndef NOMINMAX
#define NOMINMAX
#endif
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>
#else
#include <pthread.h>
#include <sys/prctl.h>
#endif

namespace viper::platform {

namespace {

// Name the thread for debuggers and profilers, and ask for short wake-ups.
void configure_sim_thread(const char* name) {
#if defined(_WIN32)
    wchar_t wide[32] = {};
    for (std::size_t i = 0; i + 1 < std::size(wide) && name[i] != '\0'; ++i) {
        wide[i] = static_cast<wchar_t>(name[i]);
    }
    (void)SetThreadDescription(GetCurrentThread(), wide);
    if (SetThreadPriority(GetCurrentThread(), THREAD_PRIORITY_HIGHEST) == 0) {
        VIPER_LOG_WARN("platform", "cannot raise the sim thread priority");
    }
#else
    (void)pthread_setname_np(pthread_self(), name);  // 15 characters at most on Linux
    // The default 50 us timer slack would add that much to every wake-up.
    if (prctl(PR_SET_TIMERSLACK, 1UL, 0UL, 0UL, 0UL) != 0) {
        VIPER_LOG_WARN("platform", "cannot set the sim thread timer slack");
    }
#endif
}

}  // namespace

SimThread::SimThread(Body body, Options options)
    : body_(std::move(body)), options_(options), clock_(options.tick_ns, options.max_ticks) {}

SimThread::~SimThread() {
    stop();
}

void SimThread::start() {
    if (thread_.joinable()) {
        return;
    }
    stop_.store(false);
    {
        const std::scoped_lock lock{mutex_};
        last_advance_ns_ = monotonic_ns();
    }
    thread_ = std::thread{[this] { run(); }};
}

void SimThread::stop() {
    if (!thread_.joinable()) {
        return;
    }
    stop_.store(true);
    thread_.join();
}

double SimThread::alpha(std::uint64_t now_ns) const noexcept {
    return clock_.alpha_after(now_ns > last_advance_ns_ ? now_ns - last_advance_ns_ : 0);
}

double SimThread::ticks_after(std::uint64_t t_ns) const noexcept {
    return clock_.ticks_after(t_ns > last_advance_ns_ ? t_ns - last_advance_ns_ : 0);
}

SimThread::Stats SimThread::take_stats() noexcept {
    return std::exchange(stats_, Stats{});
}

void SimThread::run() {
    configure_sim_thread(options_.name);
    std::unique_lock lock{mutex_};
    std::uint64_t deadline = 0;
    while (!stop_.load()) {
        const std::uint64_t now = monotonic_ns();
        if (deadline != 0) {
            const std::uint64_t late = now > deadline ? now - deadline : 0;
            ++stats_.wakes;
            stats_.sum_late_ns += late;
            stats_.max_late_ns = std::max(stats_.max_late_ns, late);
        }
        const FixedStepClock::Advance adv = clock_.advance(now - last_advance_ns_);
        last_advance_ns_ = now;
        body_(Wake{.ticks = adv.ticks, .dropped = adv.dropped, .now_ns = now});
        // Next wake: when the next tick is owed, measured from this wake so
        // the time the body took does not delay it; at least every poll period.
        deadline = now + std::min(clock_.wall_ns_to_next_tick(), options_.poll_ns);
        lock.unlock();
        sleep_until_ns(deadline);
        lock.lock();
    }
}

}  // namespace viper::platform
