#include <viper/platform/platform.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <format>
#include <system_error>
#include <thread>

#if defined(_WIN32)
#ifndef NOMINMAX
#define NOMINMAX
#endif
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>
#ifndef CREATE_WAITABLE_TIMER_HIGH_RESOLUTION
#define CREATE_WAITABLE_TIMER_HIGH_RESOLUTION 0x00000002
#endif
#endif

#ifndef VIPER_PLATFORM_TAG
#define VIPER_PLATFORM_TAG "unknown"
#endif
#ifndef VIPER_VERSION
#define VIPER_VERSION "0.0.0"
#endif
#ifndef VIPER_BUILD_TYPE
#define VIPER_BUILD_TYPE "unknown"
#endif

namespace viper::platform {

namespace {

using Clock = std::chrono::steady_clock;

Clock::time_point process_start() {
    static const Clock::time_point start = Clock::now();
    return start;
}

std::tm local_now() {
    const std::time_t t = std::time(nullptr);
    std::tm tm{};
#if defined(_WIN32)
    localtime_s(&tm, &t);
#else
    localtime_r(&t, &tm);
#endif
    return tm;
}

std::filesystem::path env_path(const char* name) {
#if defined(_WIN32)
    char* value = nullptr;
    std::size_t len = 0;
    if (_dupenv_s(&value, &len, name) != 0 || value == nullptr) {
        return {};
    }
    std::filesystem::path p{value};
    std::free(value);
    return p;
#else
    const char* value = std::getenv(name);  // NOLINT(concurrency-mt-unsafe): read at startup
    return value != nullptr && *value != '\0' ? std::filesystem::path{value}
                                              : std::filesystem::path{};
#endif
}

double wall_clock_for_logger() {
    return seconds_since_start();
}

}  // namespace

// --- clock -------------------------------------------------------------------

std::uint64_t monotonic_ns() noexcept {
    return static_cast<std::uint64_t>(
        std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now().time_since_epoch())
            .count());
}

std::uint64_t monotonic_ns(const OsTimestamp& t) noexcept {
#if defined(_WIN32)
    // steady_clock is the performance counter scaled to ns on MSVC.
    LARGE_INTEGER counter{};
    static_assert(sizeof(counter) <= sizeof(t.bytes));
    std::memcpy(&counter, t.bytes, sizeof(counter));
    LARGE_INTEGER freq{};
    if (!QueryPerformanceFrequency(&freq) || counter.QuadPart < 0 || freq.QuadPart <= 0) {
        return 0;
    }
    const auto c = static_cast<std::uint64_t>(counter.QuadPart);
    const auto f = static_cast<std::uint64_t>(freq.QuadPart);
    return (c / f) * 1'000'000'000ULL + (c % f) * 1'000'000'000ULL / f;
#else
    // steady_clock is CLOCK_MONOTONIC with libstdc++ and libc++ on Linux.
    timespec ts{};
    static_assert(sizeof(ts) <= sizeof(t.bytes));
    std::memcpy(&ts, t.bytes, sizeof(ts));
    if (ts.tv_sec < 0) {
        return 0;
    }
    return static_cast<std::uint64_t>(ts.tv_sec) * 1'000'000'000ULL +
           static_cast<std::uint64_t>(ts.tv_nsec);
#endif
}

double seconds_since_start() noexcept {
    return std::chrono::duration<double>(Clock::now() - process_start()).count();
}

void sleep_for_ns(std::uint64_t ns) {
    std::this_thread::sleep_for(std::chrono::nanoseconds{static_cast<std::int64_t>(ns)});
}

void sleep_until_ns(std::uint64_t deadline_ns) {
#if defined(_WIN32)
    // Sleep() and the default timer tick are 1-16 ms; a high-resolution
    // waitable timer (Windows 10 1803+) wakes within about 0.5 ms.
    struct Timer {
        HANDLE handle = CreateWaitableTimerExW(
            nullptr, nullptr, CREATE_WAITABLE_TIMER_HIGH_RESOLUTION, TIMER_ALL_ACCESS);
        Timer() = default;
        Timer(const Timer&) = delete;
        Timer& operator=(const Timer&) = delete;
        Timer(Timer&&) = delete;
        Timer& operator=(Timer&&) = delete;
        ~Timer() {
            if (handle != nullptr) {
                CloseHandle(handle);
            }
        }
    };
    thread_local const Timer timer;
    const std::uint64_t now = monotonic_ns();
    if (now >= deadline_ns) {
        return;
    }
    if (timer.handle == nullptr) {
        sleep_for_ns(deadline_ns - now);
        return;
    }
    LARGE_INTEGER due{};
    due.QuadPart = -static_cast<LONGLONG>((deadline_ns - now + 99) / 100);  // relative, 100 ns
    if (SetWaitableTimerEx(timer.handle, &due, 0, nullptr, nullptr, nullptr, 0) != 0) {
        (void)WaitForSingleObject(timer.handle, INFINITE);
    } else {
        sleep_for_ns(deadline_ns - now);
    }
#else
    // steady_clock is CLOCK_MONOTONIC here, so an absolute sleep has no drift.
    std::this_thread::sleep_until(
        Clock::time_point{std::chrono::nanoseconds{static_cast<std::int64_t>(deadline_ns)}});
#endif
}

std::string local_time_text() {
    const std::tm tm = local_now();
    return std::format("{:04}-{:02}-{:02} {:02}:{:02}:{:02}", tm.tm_year + 1900, tm.tm_mon + 1,
                       tm.tm_mday, tm.tm_hour, tm.tm_min, tm.tm_sec);
}

std::string local_time_stamp() {
    const std::tm tm = local_now();
    return std::format("{:04}{:02}{:02}-{:02}{:02}{:02}", tm.tm_year + 1900, tm.tm_mon + 1,
                       tm.tm_mday, tm.tm_hour, tm.tm_min, tm.tm_sec);
}

// --- paths -------------------------------------------------------------------

std::filesystem::path state_dir() {
#if defined(_WIN32)
    if (auto base = env_path("LOCALAPPDATA"); !base.empty()) {
        return base / "Viper";
    }
#else
    if (auto base = env_path("XDG_STATE_HOME"); !base.empty()) {
        return base / "viper";
    }
    if (auto home = env_path("HOME"); !home.empty()) {
        return home / ".local" / "state" / "viper";
    }
#endif
    return std::filesystem::current_path() / "viper-state";
}

std::filesystem::path cache_dir() {
#if defined(_WIN32)
    if (auto base = env_path("LOCALAPPDATA"); !base.empty()) {
        return base / "Viper" / "cache";
    }
#else
    if (auto base = env_path("XDG_CACHE_HOME"); !base.empty()) {
        return base / "viper";
    }
    if (auto home = env_path("HOME"); !home.empty()) {
        return home / ".cache" / "viper";
    }
#endif
    return std::filesystem::current_path() / "viper-cache";
}

std::filesystem::path config_dir() {
#if defined(_WIN32)
    if (auto base = env_path("APPDATA"); !base.empty()) {
        return base / "Viper";
    }
#else
    if (auto base = env_path("XDG_CONFIG_HOME"); !base.empty()) {
        return base / "viper";
    }
    if (auto home = env_path("HOME"); !home.empty()) {
        return home / ".config" / "viper";
    }
#endif
    return std::filesystem::current_path() / "viper-config";
}

std::filesystem::path default_log_dir() {
    return state_dir() / "logs";
}

std::string platform_tag() {
    return VIPER_PLATFORM_TAG;
}

// --- session -------------------------------------------------------------------

Session::Session(SessionOptions options) {
    (void)seconds_since_start();  // start the session clock now
    core::Logger& log = core::Logger::instance();
    log.set_wall_clock(&wall_clock_for_logger);
    log.set_level(std::min(options.console_level, options.file_level));

    if (options.console) {
        console_ = std::make_shared<core::ConsoleSink>();
        console_->min_level = options.console_level;
        log.add_sink(console_);
    }
    ring_ = std::make_shared<core::RingSink>();
    ring_->min_level = core::LogLevel::Info;
    log.add_sink(ring_);

    const std::filesystem::path dir = options.log_dir.empty() ? default_log_dir() : options.log_dir;
    std::error_code ec;
    std::filesystem::create_directories(dir, ec);
    const std::string stem = options.app_name + "-" + local_time_stamp();
    log_path_ = dir / (stem + ".log");
    for (int n = 2; std::filesystem::exists(log_path_, ec) && n < 100; ++n) {
        log_path_ = dir / std::format("{}-{}.log", stem, n);
    }
    file_ = std::make_shared<core::FileSink>(log_path_.string());
    file_->min_level = options.file_level;
    file_ok_ = file_->is_open();
    if (file_ok_) {
        log.add_sink(file_);
    }

    std::string cmdline;
    for (const std::string& a : options.args) {
        cmdline += (cmdline.empty() ? "" : " ") + a;
    }
    VIPER_LOG_INFO("session", "{} {} ({} build, {}), started {}", options.app_name, VIPER_VERSION,
                   VIPER_BUILD_TYPE, VIPER_PLATFORM_TAG, local_time_text());
    VIPER_LOG_INFO("session", "command line: {}", cmdline);
    if (file_ok_) {
        VIPER_LOG_INFO("session", "log file: {}", log_path_.string());
    } else {
        VIPER_LOG_WARN("session", "cannot open log file {}; logging to the console only",
                       log_path_.string());
    }
}

Session::~Session() {
    core::Logger& log = core::Logger::instance();
    VIPER_LOG_INFO("session", "session ends: {} warning(s), {} error(s), {:.1f} s",
                   log.count(core::LogLevel::Warn), log.count(core::LogLevel::Error),
                   seconds_since_start());
    log.flush();
    log.remove_sink(console_.get());
    log.remove_sink(file_.get());
    log.remove_sink(ring_.get());
    log.clear_sim_tick();
}

// --- pacing ----------------------------------------------------------------------

FixedStepClock::Advance FixedStepClock::advance(std::uint64_t wall_dt_ns) {
    Advance a;
    if (!paused_) {
        const double scaled = static_cast<double>(wall_dt_ns) * time_scale_ + scale_remainder_ns_;
        const auto whole = static_cast<std::uint64_t>(scaled);
        scale_remainder_ns_ = scaled - static_cast<double>(whole);
        accumulator_ns_ += whole;
    }
    std::uint64_t n = accumulator_ns_ / tick_ns_;
    if (n > max_ticks_) {
        a.dropped = n - max_ticks_;
        total_dropped_ += a.dropped;
        accumulator_ns_ -= a.dropped * tick_ns_;
        n = max_ticks_;
    }
    accumulator_ns_ -= n * tick_ns_;
    a.ticks = static_cast<std::uint32_t>(n);
    a.alpha = static_cast<double>(accumulator_ns_) / static_cast<double>(tick_ns_);
    return a;
}

std::uint64_t FixedStepClock::wall_ns_to_next_tick() const noexcept {
    if (paused_ || time_scale_ <= 0.0) {
        return ~std::uint64_t{0};
    }
    if (accumulator_ns_ >= tick_ns_) {
        return 0;
    }
    const double owed = static_cast<double>(tick_ns_ - accumulator_ns_) - scale_remainder_ns_;
    return owed <= 0.0 ? 0 : static_cast<std::uint64_t>(std::ceil(owed / time_scale_));
}

double FixedStepClock::alpha_after(std::uint64_t wall_ns) const noexcept {
    return std::clamp(ticks_after(wall_ns), 0.0, 1.0);
}

double FixedStepClock::ticks_after(std::uint64_t wall_ns) const noexcept {
    const double scaled = paused_ ? 0.0 : static_cast<double>(wall_ns) * time_scale_;
    return (static_cast<double>(accumulator_ns_) + scale_remainder_ns_ + scaled) /
           static_cast<double>(tick_ns_);
}

// --- profiler --------------------------------------------------------------------

TimingStats summarize(std::vector<double>& samples_ms) {
    TimingStats s;
    s.count = samples_ms.size();
    if (samples_ms.empty()) {
        return s;
    }
    double sum = 0.0;
    for (const double v : samples_ms) {
        sum += v;
    }
    s.mean_ms = sum / static_cast<double>(samples_ms.size());
    std::sort(samples_ms.begin(), samples_ms.end());
    const auto p99 =
        std::min(samples_ms.size() - 1,
                 static_cast<std::size_t>(0.99 * static_cast<double>(samples_ms.size())));
    s.p99_ms = samples_ms[p99];
    s.max_ms = samples_ms.back();
    return s;
}

bool RunProfiler::maybe_report(double now_s) {
    if (window_start_s_ < 0.0) {
        window_start_s_ = now_s;
        return false;
    }
    if (now_s - window_start_s_ < interval_s_) {
        return false;
    }
    build_and_log(now_s);
    return true;
}

void RunProfiler::report_now(double now_s) {
    if (window_start_s_ >= 0.0 && (!tick_ms_.empty() || !frame_ms_.empty())) {
        build_and_log(now_s);
    }
}

void RunProfiler::build_and_log(double now_s) {
    Report r;
    r.wall_seconds = now_s - window_start_s_;
    const double window = r.wall_seconds > 0.0 ? r.wall_seconds : 1.0;
    r.ticks_per_second = static_cast<double>(tick_ms_.size()) / window;
    r.frames_per_second = static_cast<double>(frame_ms_.size()) / window;
    r.tick = summarize(tick_ms_);
    r.frame = summarize(frame_ms_);
    r.dropped_ticks = dropped_;
    last_ = r;

    if (r.frame.count > 0) {
        VIPER_LOG_INFO("perf",
                       "{:.1f} ticks/s, tick mean {:.3f} ms p99 {:.3f} max {:.3f} | {:.1f} fps, "
                       "frame mean {:.2f} ms p99 {:.2f} max {:.2f} | dropped ticks {}",
                       r.ticks_per_second, r.tick.mean_ms, r.tick.p99_ms, r.tick.max_ms,
                       r.frames_per_second, r.frame.mean_ms, r.frame.p99_ms, r.frame.max_ms,
                       r.dropped_ticks);
    } else {
        VIPER_LOG_INFO("perf", "{:.1f} ticks/s, tick mean {:.3f} ms p99 {:.3f} max {:.3f}",
                       r.ticks_per_second, r.tick.mean_ms, r.tick.p99_ms, r.tick.max_ms);
    }
    if (r.dropped_ticks > 0) {
        VIPER_LOG_WARN("perf", "fell behind real time: {} sim ticks dropped in {:.1f} s",
                       r.dropped_ticks, r.wall_seconds);
    }
    tick_ms_.clear();
    frame_ms_.clear();
    dropped_ = 0;
    window_start_s_ = now_s;
}

}  // namespace viper::platform
