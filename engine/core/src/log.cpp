#include <viper/core/log.hpp>

#include <algorithm>
#include <cstdio>

namespace viper::core {

std::string_view to_string(LogLevel level) noexcept {
    switch (level) {
        case LogLevel::Trace: return "TRACE";
        case LogLevel::Debug: return "DEBUG";
        case LogLevel::Info: return "INFO";
        case LogLevel::Warn: return "WARN";
        case LogLevel::Error: return "ERROR";
        case LogLevel::Off: return "OFF";
    }
    return "?";
}

bool parse_log_level(std::string_view text, LogLevel& out) noexcept {
    constexpr std::array<std::pair<std::string_view, LogLevel>, 6> kNames{{
        {"trace", LogLevel::Trace},
        {"debug", LogLevel::Debug},
        {"info", LogLevel::Info},
        {"warn", LogLevel::Warn},
        {"error", LogLevel::Error},
        {"off", LogLevel::Off},
    }};
    for (const auto& [name, level] : kNames) {
        if (text == name) {
            out = level;
            return true;
        }
    }
    return false;
}

std::string format_log_line(const LogRecord& r) {
    std::string line;
    line.reserve(64 + r.message.size());
    if (r.has_wall) {
        line += std::format("[{:9.3f}] ", r.wall_seconds);
    } else {
        line += "[         ] ";
    }
    if (r.has_tick) {
        line += std::format("[t={:>10}] ", r.tick);
    } else {
        line += "[            ] ";
    }
    line += std::format("{:<5} {:<8} ", to_string(r.level), r.category);
    line += r.message;
    return line;
}

void ConsoleSink::write(const LogRecord& /*record*/, std::string_view line) {
    std::fwrite(line.data(), 1, line.size(), stderr);
    std::fputc('\n', stderr);
}

void ConsoleSink::flush() {
    std::fflush(stderr);
}

FileSink::FileSink(const std::string& path) : out_(path, std::ios::out | std::ios::app) {}

void FileSink::write(const LogRecord& record, std::string_view line) {
    if (!out_) {
        return;
    }
    out_ << line << '\n';
    if (record.level >= LogLevel::Warn) {
        out_.flush();
    }
}

void FileSink::flush() {
    out_.flush();
}

void RingSink::write(const LogRecord& record, std::string_view line) {
    const std::lock_guard lock{mutex_};
    lines_.push_back({record.level, std::string{line}});
    while (lines_.size() > capacity_) {
        lines_.pop_front();
    }
    ++sequence_;
}

std::uint64_t RingSink::copy_since(std::uint64_t after, std::vector<Line>& out) const {
    const std::lock_guard lock{mutex_};
    const std::uint64_t first_seq = sequence_ - lines_.size() + 1;  // sequence of lines_.front()
    std::uint64_t start = after + 1 > first_seq ? after + 1 : first_seq;
    for (std::uint64_t s = start; s <= sequence_; ++s) {
        out.push_back(lines_[static_cast<std::size_t>(s - first_seq)]);
    }
    return sequence_;
}

Logger& Logger::instance() {
    static Logger logger;
    return logger;
}

void Logger::add_sink(std::shared_ptr<LogSink> sink) {
    const std::lock_guard lock{mutex_};
    sinks_.push_back(std::move(sink));
}

void Logger::remove_sink(const LogSink* sink) {
    const std::lock_guard lock{mutex_};
    std::erase_if(sinks_, [sink](const auto& s) { return s.get() == sink; });
}

void Logger::clear_sinks() {
    const std::lock_guard lock{mutex_};
    for (const auto& s : sinks_) {
        s->flush();
    }
    sinks_.clear();
}

void Logger::set_category_level(std::string_view category, LogLevel level) {
    const std::lock_guard lock{mutex_};
    category_levels_.insert_or_assign(std::string{category}, level);
    has_category_levels_.store(true, std::memory_order_relaxed);
}

bool Logger::enabled(LogLevel level, std::string_view category) const {
    if (level == LogLevel::Off) {
        return false;
    }
    if (!has_category_levels_.load(std::memory_order_relaxed)) {
        return level >= level_.load(std::memory_order_relaxed);
    }
    const std::lock_guard lock{mutex_};
    // The longest configured prefix that ends at a '.' boundary wins.
    std::string_view probe = category;
    for (;;) {
        if (auto it = category_levels_.find(probe); it != category_levels_.end()) {
            return level >= it->second;
        }
        const auto dot = probe.rfind('.');
        if (dot == std::string_view::npos) {
            break;
        }
        probe = probe.substr(0, dot);
    }
    return level >= level_.load(std::memory_order_relaxed);
}

void Logger::write(LogLevel level, std::string_view category, std::string_view message) {
    LogRecord r;
    r.level = level;
    r.category = category;
    r.message = message;
    r.has_tick = has_tick_.load(std::memory_order_relaxed);
    r.tick = tick_.load(std::memory_order_relaxed);
    if (const WallClockFn clock = wall_clock_.load(); clock != nullptr) {
        r.has_wall = true;
        r.wall_seconds = clock();
    }
    const std::string line = format_log_line(r);
    counts_[static_cast<std::size_t>(level)].fetch_add(1, std::memory_order_relaxed);

    const std::lock_guard lock{mutex_};
    for (const auto& s : sinks_) {
        if (level >= s->min_level) {
            s->write(r, line);
        }
    }
}

void Logger::flush() {
    const std::lock_guard lock{mutex_};
    for (const auto& s : sinks_) {
        s->flush();
    }
}

std::uint64_t Logger::count(LogLevel level) const noexcept {
    return counts_[static_cast<std::size_t>(level)].load(std::memory_order_relaxed);
}

}  // namespace viper::core
