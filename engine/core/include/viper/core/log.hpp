// Structured logging: categories, levels, several sinks.
//
// Every record carries its level, a category ("sim", "sim.hash", "vk",
// "console", ...), the sim tick if a sim is running, and the wall time since
// the session started if the platform layer provided a clock. Engine code
// (outside engine/platform) never reads the wall clock itself (DR-02), so the
// clock is injected with set_wall_clock().
//
// Logging is for people, never for sim state: nothing the sim does may depend
// on what was logged.
//
//   VIPER_LOG_INFO("sim", "loaded {} entities", n);
//   VIPER_LOG_WARN("vk", "swapchain out of date ({}x{})", w, h);
//
// The macros check the level before formatting, so a disabled debug line
// costs one comparison.
#pragma once

#include <array>
#include <atomic>
#include <cstdint>
#include <deque>
#include <format>
#include <fstream>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <string_view>
#include <vector>

namespace viper::core {

enum class LogLevel : std::uint8_t { Trace, Debug, Info, Warn, Error, Off };

[[nodiscard]] std::string_view to_string(LogLevel level) noexcept;
[[nodiscard]] bool parse_log_level(std::string_view text, LogLevel& out) noexcept;

struct LogRecord {
    LogLevel level = LogLevel::Info;
    std::string_view category;
    std::string_view message;
    bool has_tick = false;
    std::uint64_t tick = 0;
    bool has_wall = false;
    double wall_seconds = 0.0;
};

// One formatted line, without a trailing newline:
//   [   12.345] [t=      4800] WARN  vk       swapchain out of date
[[nodiscard]] std::string format_log_line(const LogRecord& r);

class LogSink {
public:
    LogSink() = default;
    LogSink(const LogSink&) = delete;
    LogSink& operator=(const LogSink&) = delete;
    LogSink(LogSink&&) = delete;
    LogSink& operator=(LogSink&&) = delete;
    virtual ~LogSink() = default;

    // Called with the logger's lock held, so sinks need no locking of their own.
    virtual void write(const LogRecord& record, std::string_view line) = 0;
    virtual void flush() {}

    LogLevel min_level = LogLevel::Trace;
};

// Writes to stderr.
class ConsoleSink final : public LogSink {
public:
    void write(const LogRecord& record, std::string_view line) override;
    void flush() override;
};

// Appends to a file; flushes after every warning or error so a crash keeps them.
class FileSink final : public LogSink {
public:
    explicit FileSink(const std::string& path);
    [[nodiscard]] bool is_open() const { return out_.is_open(); }
    void write(const LogRecord& record, std::string_view line) override;
    void flush() override;

private:
    std::ofstream out_;
};

// Keeps the last N lines for an in-game console window.
class RingSink final : public LogSink {
public:
    struct Line {
        LogLevel level;
        std::string text;
    };

    explicit RingSink(std::size_t capacity = 2000) : capacity_(capacity) {}
    void write(const LogRecord& record, std::string_view line) override;

    // Copies lines newer than `after` (a sequence number) into out and returns
    // the newest sequence number. Thread-safe against concurrent logging.
    std::uint64_t copy_since(std::uint64_t after, std::vector<Line>& out) const;

private:
    mutable std::mutex mutex_;
    std::deque<Line> lines_;
    std::size_t capacity_;
    std::uint64_t sequence_ = 0;
};

class Logger {
public:
    using WallClockFn = double (*)();

    static Logger& instance();

    void add_sink(std::shared_ptr<LogSink> sink);
    void remove_sink(const LogSink* sink);
    void clear_sinks();

    void set_level(LogLevel level) noexcept { level_.store(level, std::memory_order_relaxed); }
    [[nodiscard]] LogLevel level() const noexcept { return level_.load(std::memory_order_relaxed); }
    // A category level overrides the global level for that category and its
    // children ("sim" also covers "sim.hash").
    void set_category_level(std::string_view category, LogLevel level);

    [[nodiscard]] bool enabled(LogLevel level, std::string_view category) const;

    void write(LogLevel level, std::string_view category, std::string_view message);
    void flush();

    void set_wall_clock(WallClockFn fn) noexcept { wall_clock_.store(fn); }
    void set_sim_tick(std::uint64_t tick) noexcept {
        tick_.store(tick, std::memory_order_relaxed);
        has_tick_.store(true, std::memory_order_relaxed);
    }
    void clear_sim_tick() noexcept { has_tick_.store(false, std::memory_order_relaxed); }

    // Number of records written per level since start (for end-of-run summaries).
    [[nodiscard]] std::uint64_t count(LogLevel level) const noexcept;

private:
    Logger() = default;

    std::atomic<LogLevel> level_{LogLevel::Info};
    std::atomic<WallClockFn> wall_clock_{nullptr};
    std::atomic<std::uint64_t> tick_{0};
    std::atomic<bool> has_tick_{false};
    std::array<std::atomic<std::uint64_t>, 6> counts_{};
    std::atomic<bool> has_category_levels_{false};

    mutable std::mutex mutex_;
    std::vector<std::shared_ptr<LogSink>> sinks_;
    std::map<std::string, LogLevel, std::less<>> category_levels_;
};

}  // namespace viper::core

#define VIPER_LOG_AT(level, category, ...)                                       \
    do {                                                                         \
        ::viper::core::Logger& viper_log_l_ = ::viper::core::Logger::instance(); \
        if (viper_log_l_.enabled((level), (category))) {                         \
            viper_log_l_.write((level), (category), std::format(__VA_ARGS__));   \
        }                                                                        \
    } while (false)

#define VIPER_LOG_TRACE(category, ...) \
    VIPER_LOG_AT(::viper::core::LogLevel::Trace, category, __VA_ARGS__)
#define VIPER_LOG_DEBUG(category, ...) \
    VIPER_LOG_AT(::viper::core::LogLevel::Debug, category, __VA_ARGS__)
#define VIPER_LOG_INFO(category, ...) \
    VIPER_LOG_AT(::viper::core::LogLevel::Info, category, __VA_ARGS__)
#define VIPER_LOG_WARN(category, ...) \
    VIPER_LOG_AT(::viper::core::LogLevel::Warn, category, __VA_ARGS__)
#define VIPER_LOG_ERROR(category, ...) \
    VIPER_LOG_AT(::viper::core::LogLevel::Error, category, __VA_ARGS__)
