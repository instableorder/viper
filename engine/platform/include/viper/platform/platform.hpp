// Platform services without a window: wall clock, paths, session logging,
// the real-time pacing of the sim and the tick/frame profiler.
//
// engine/platform is the only engine module that may read the wall clock
// (DR-02; tools/lint/check_sim_rules.py enforces it). Everything here is
// presentation or pacing: it decides how many sim ticks to run and when, never
// what they compute.
#pragma once

#include <viper/core/log.hpp>

#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <memory>
#include <string>
#include <vector>

namespace viper::platform {

// --- clock -------------------------------------------------------------------

// Monotonic nanoseconds since an arbitrary start.
[[nodiscard]] std::uint64_t monotonic_ns() noexcept;
// A time stamp in the OS's own monotonic format (Linux: a struct timespec on
// CLOCK_MONOTONIC; Windows: a performance counter value), for APIs that
// convert their clocks into it (OpenXR). Opaque, so callers outside
// engine/platform need no time headers (DR-02 source rules).
struct OsTimestamp {
    alignas(8) std::byte bytes[16]{};
    [[nodiscard]] void* data() noexcept { return bytes; }
};
// The monotonic_ns() reading of such a time stamp (0 if it is before the start).
[[nodiscard]] std::uint64_t monotonic_ns(const OsTimestamp& t) noexcept;
// Seconds since the first call to any clock function in this process.
[[nodiscard]] double seconds_since_start() noexcept;
void sleep_for_ns(std::uint64_t ns);
// Sleeps until monotonic_ns() >= deadline_ns, with sub-millisecond precision
// where the OS allows it (a high-resolution waitable timer on Windows, an
// absolute clock_nanosleep on Linux). Returns at once if the deadline passed.
void sleep_until_ns(std::uint64_t deadline_ns);
// Local time as "2026-12-15 03:04:05" and "20261215-030405".
[[nodiscard]] std::string local_time_text();
[[nodiscard]] std::string local_time_stamp();

// --- paths -------------------------------------------------------------------

// Per-user state directory: $XDG_STATE_HOME/viper or ~/.local/state/viper on
// Linux, %LOCALAPPDATA%\Viper on Windows. Falls back to ./viper-state.
[[nodiscard]] std::filesystem::path state_dir();
[[nodiscard]] std::filesystem::path default_log_dir();
// Per-user settings (input bindings): $XDG_CONFIG_HOME/viper or
// ~/.config/viper on Linux, %APPDATA%\Viper on Windows. Falls back to
// ./viper-config.
[[nodiscard]] std::filesystem::path config_dir();
// Per-user cache (downloads, baked data): $XDG_CACHE_HOME/viper or
// ~/.cache/viper on Linux, %LOCALAPPDATA%\Viper\cache on Windows. Falls back
// to ./viper-cache.
[[nodiscard]] std::filesystem::path cache_dir();

// --- session log -------------------------------------------------------------

struct SessionOptions {
    std::string app_name = "viper";
    std::filesystem::path log_dir;  // empty: default_log_dir()
    core::LogLevel console_level = core::LogLevel::Info;
    core::LogLevel file_level = core::LogLevel::Debug;
    bool console = true;
    std::vector<std::string> args;  // command line, for the header
};

// One log file per session: <log_dir>/<app>-<YYYYMMDD-HHMMSS>[-N].log. While a
// Session exists the logger writes to that file, to stderr and to an
// in-memory ring for the in-game console. The destructor logs a summary
// (warning and error counts) and detaches the sinks.
class Session {
public:
    explicit Session(SessionOptions options);
    Session(const Session&) = delete;
    Session& operator=(const Session&) = delete;
    Session(Session&&) = delete;
    Session& operator=(Session&&) = delete;
    ~Session();

    [[nodiscard]] const std::filesystem::path& log_path() const noexcept { return log_path_; }
    [[nodiscard]] bool file_ok() const noexcept { return file_ok_; }
    [[nodiscard]] const std::shared_ptr<core::RingSink>& ring() const noexcept { return ring_; }

private:
    std::filesystem::path log_path_;
    bool file_ok_ = false;
    std::shared_ptr<core::LogSink> console_;
    std::shared_ptr<core::FileSink> file_;
    std::shared_ptr<core::RingSink> ring_;
};

// --- real-time pacing ----------------------------------------------------------

// Turns wall time into a whole number of sim ticks plus an interpolation
// factor for the renderer (DR-02). Integer nanoseconds, so it never drifts.
// Time scale multiplies sim time per wall second (time acceleration runs more
// ticks; the tick length never changes). If the machine falls behind by more
// than max_ticks_per_advance, the excess is dropped and counted: the sim runs
// slower, never differently.
class FixedStepClock {
public:
    struct Advance {
        std::uint32_t ticks = 0;
        double alpha = 0.0;         // [0, 1): position between the last two ticks
        std::uint64_t dropped = 0;  // ticks skipped this time because we fell behind
    };

    explicit FixedStepClock(std::uint64_t tick_ns = 2'500'000, std::uint32_t max_ticks = 200)
        : tick_ns_(tick_ns), max_ticks_(max_ticks) {}

    Advance advance(std::uint64_t wall_dt_ns);

    void set_time_scale(double scale) noexcept { time_scale_ = scale < 0.0 ? 0.0 : scale; }
    [[nodiscard]] double time_scale() const noexcept { return time_scale_; }
    void set_paused(bool paused) noexcept { paused_ = paused; }
    [[nodiscard]] bool paused() const noexcept { return paused_; }
    [[nodiscard]] std::uint64_t total_dropped() const noexcept { return total_dropped_; }
    // Nanoseconds of sim time owed but not yet run.
    [[nodiscard]] std::uint64_t pending_ns() const noexcept { return accumulator_ns_; }
    [[nodiscard]] std::uint64_t tick_ns() const noexcept { return tick_ns_; }
    // Wall nanoseconds after the last advance() until the next tick is owed
    // (rounded up); UINT64_MAX while paused or at time scale 0.
    [[nodiscard]] std::uint64_t wall_ns_to_next_tick() const noexcept;
    // Interpolation factor wall_ns after the last advance(), in [0, 1]: what
    // advance(wall_ns) would give as alpha, without running the ticks.
    [[nodiscard]] double alpha_after(std::uint64_t wall_ns) const noexcept;
    // The same without the clamp: ticks past the newest one, wall_ns after
    // the last advance() (above 1 for a time beyond the next tick).
    [[nodiscard]] double ticks_after(std::uint64_t wall_ns) const noexcept;

private:
    std::uint64_t tick_ns_;
    std::uint32_t max_ticks_;
    std::uint64_t accumulator_ns_ = 0;
    double time_scale_ = 1.0;
    double scale_remainder_ns_ = 0.0;
    bool paused_ = false;
    std::uint64_t total_dropped_ = 0;
};

// --- profiler ------------------------------------------------------------------

struct TimingStats {
    std::uint64_t count = 0;
    double mean_ms = 0.0;
    double p99_ms = 0.0;
    double max_ms = 0.0;
};

[[nodiscard]] TimingStats summarize(std::vector<double>& samples_ms);

// Collects tick and frame durations and logs a summary line ("perf") every
// report interval: tick rate, tick time, frame rate, frame time. The latest
// summary is also kept for the on-screen overlay.
class RunProfiler {
public:
    struct Report {
        double wall_seconds = 0.0;  // length of the reporting window
        double ticks_per_second = 0.0;
        double frames_per_second = 0.0;
        TimingStats tick;
        TimingStats frame;
        std::uint64_t dropped_ticks = 0;
    };

    explicit RunProfiler(double report_interval_s = 5.0) : interval_s_(report_interval_s) {}

    void record_tick(std::uint64_t ns) { tick_ms_.push_back(static_cast<double>(ns) * 1e-6); }
    void record_frame(std::uint64_t ns) { frame_ms_.push_back(static_cast<double>(ns) * 1e-6); }
    void record_dropped(std::uint64_t ticks) { dropped_ += ticks; }

    // Call once per loop iteration; logs and returns true when a report is due.
    bool maybe_report(double now_s);
    // Log a report now (end of run), if anything was recorded.
    void report_now(double now_s);

    [[nodiscard]] const Report& last() const noexcept { return last_; }

private:
    void build_and_log(double now_s);

    double interval_s_;
    double window_start_s_ = -1.0;
    std::vector<double> tick_ms_;
    std::vector<double> frame_ms_;
    std::uint64_t dropped_ = 0;
    Report last_;
};

// --- misc ----------------------------------------------------------------------

// "Linux-clang-x86_64" style tag, as the build's determinism goldens use.
[[nodiscard]] std::string platform_tag();

}  // namespace viper::platform
