#include <viper/core/words.hpp>
#include <viper/mission/route.hpp>

#include <array>
#include <cmath>
#include <format>
#include <fstream>
#include <iterator>
#include <utility>

namespace viper::mission {

namespace {

constexpr int kDay = 86'400;  // s

constexpr std::array<std::pair<Steerpoint::Kind, std::string_view>, 3> kKinds{{
    {Steerpoint::Kind::Turn, "turn"},
    {Steerpoint::Kind::Initial, "initial"},
    {Steerpoint::Kind::Target, "target"},
}};

std::optional<Steerpoint::Kind> kind_of(std::string_view text) {
    for (const auto& [kind, name] : kKinds) {
        if (name == text) {
            return kind;
        }
    }
    return std::nullopt;
}

// HH:MM or HH:MM:SS, two digits each.
std::optional<int> time_of(std::string_view text) {
    if (text.size() != 5 && text.size() != 8) {
        return std::nullopt;
    }
    std::array<int, 3> parts{};
    for (std::size_t i = 0; i < text.size(); ++i) {
        const char c = text[i];
        if (i % 3 == 2) {
            if (c != ':') {
                return std::nullopt;
            }
        } else if (c < '0' || c > '9') {
            return std::nullopt;
        } else {
            parts.at(i / 3) = parts.at(i / 3) * 10 + (c - '0');
        }
    }
    const auto [hours, minutes, seconds] = parts;
    if (hours > 23 || minutes > 59 || seconds > 59) {
        return std::nullopt;
    }
    return (hours * 60 + minutes) * 60 + seconds;
}

std::optional<double> number_within(std::string_view text, double low, double high) {
    const std::optional<double> v = core::to_number(text);
    return v && *v >= low && *v <= high ? v : std::nullopt;
}

// What is wrong with the value of this key; empty: nothing.
std::string set(Steerpoint& s, const core::Word& word, bool& has_altitude) {
    constexpr double kFastest = 3000.0;  // knots: no typing error is that small
    if (word.key == "alt") {
        const std::optional<double> v = number_within(word.value, -1500.0, kHighestFt);
        s.altitude_ft = v.value_or(0.0);
        has_altitude = true;
        return v ? "" : std::format("'{}' is no altitude up to {:.0f} ft", word.value, kHighestFt);
    }
    if (word.key == "speed") {
        s.speed_kt = number_within(word.value, 1.0, kFastest);
        return s.speed_kt ? "" : std::format("'{}' is no speed in knots", word.value);
    }
    if (word.key == "time") {
        s.time_s = time_of(word.value);
        return s.time_s ? "" : std::format("'{}' is no time like 18:50:00", word.value);
    }
    if (word.key == "kind") {
        const std::optional<Steerpoint::Kind> kind = kind_of(word.value);
        s.kind = kind.value_or(s.kind);
        return kind ? "" : std::format("'{}' is none of turn, initial and target", word.value);
    }
    if (word.key == "name") {
        s.name = word.value;
        return "";
    }
    return std::format("'{}' is not known here", word.key.empty() ? word.value : word.key);
}

// "310/20"; the direction first.
std::optional<Wind> wind_of(std::string_view text) {
    if (text.empty() || text == "calm") {
        return Wind{};
    }
    const std::size_t slash = text.find('/');
    if (slash == std::string_view::npos) {
        return std::nullopt;
    }
    constexpr double kStrongest = 150.0;  // knots
    const std::optional<double> from = number_within(text.substr(0, slash), 0.0, 360.0);
    const std::optional<double> knots = number_within(text.substr(slash + 1), 0.0, kStrongest);
    return from && knots ? std::optional{Wind{*from, *knots}} : std::nullopt;
}

// What is wrong with the value of this key; empty: nothing.
std::string set(Flight& f, const core::Word& word) {
    if (word.key == "takeoff") {
        f.takeoff_s = time_of(word.value);
        return f.takeoff_s ? "" : std::format("'{}' is no time like 18:30", word.value);
    }
    if (word.key == "wind") {
        f.wind = wind_of(word.value);
        return f.wind ? "" : std::format("'{}' is no wind like 310/20", word.value);
    }
    if (word.key == "stores") {
        f.stores = word.value;
        return "";
    }
    return std::format("'{}' is not known here", word.key.empty() ? word.value : word.key);
}

// What is wrong with the line `flight`; empty: nothing.
std::string read(const std::vector<core::Word>& words, Flight& f) {
    for (std::size_t i = 1; i < words.size(); ++i) {
        std::string problem = set(f, words[i]);
        if (!problem.empty()) {
            return problem;
        }
    }
    return "";
}

// What is wrong with the line of a steerpoint; empty: nothing.
std::string read(const std::vector<core::Word>& words, bool first, Steerpoint& s) {
    if (!words[0].key.empty() || words[0].value != "steerpoint") {
        return "a line begins with 'steerpoint' or 'flight'";
    }
    const auto place = [&](std::size_t i, double most) {
        return i < words.size() && words[i].key.empty() ? number_within(words[i].value, -most, most)
                                                        : std::nullopt;
    };
    const std::optional<double> lat = place(1, 89.0);
    const std::optional<double> lon = place(2, 180.0);
    if (!lat || !lon) {
        return "latitude and longitude in degrees come first";
    }
    s.lat_deg = *lat;
    s.lon_deg = *lon;
    bool has_altitude = false;
    for (std::size_t i = 3; i < words.size(); ++i) {
        std::string problem = set(s, words[i], has_altitude);
        if (!problem.empty()) {
            return problem;
        }
    }
    if (!has_altitude) {
        return "alt= is missing";
    }
    if (first && (s.speed_kt || s.time_s)) {
        return "the first steerpoint is where the route begins: it has no speed and no time";
    }
    if (s.speed_kt && s.time_s) {
        return "a steerpoint has a speed or a time, not both";
    }
    return "";
}

// Without what the file cannot hold.
std::string writable(std::string_view value) {
    std::string text{value};
    std::erase_if(text, [](char c) { return c == '"' || static_cast<unsigned char>(c) < ' '; });
    return text;
}

// What is wrong with it; empty: nothing.
std::string add_steerpoint(const std::vector<core::Word>& words, Route& route) {
    Steerpoint s;
    std::string problem = read(words, route.empty(), s);
    if (problem.empty() && route.size() == kMostSteerpoints) {
        problem = std::format("a route has at most {} steerpoints", kMostSteerpoints);
    }
    if (problem.empty()) {
        route.push_back(std::move(s));
    }
    return problem;
}

}  // namespace

bool parse_plan(std::string_view text, Plan& out, std::vector<RouteError>& errors) {
    out = {};
    Route& route = out.route;
    const std::size_t errors_before = errors.size();
    std::vector<core::Word> words;
    for (int line = 1; !text.empty(); ++line) {
        const std::size_t end = text.find('\n');
        std::string_view one = text.substr(0, end);
        text.remove_prefix(end == std::string_view::npos ? text.size() : end + 1);
        if (one.ends_with('\r')) {
            one.remove_suffix(1);
        }
        std::string problem;
        if (core::split_words(one, words, problem)) {
            if (words.empty()) {
                continue;
            }
            if (words[0].key.empty() && words[0].value == "flight") {
                problem = read(words, out.flight);
            } else {
                problem = add_steerpoint(words, route);
            }
        }
        if (!problem.empty()) {
            errors.push_back({line, std::move(problem)});
        }
    }
    return errors.size() == errors_before;
}

std::optional<Plan> load_plan(const std::filesystem::path& file, std::string& error) {
    std::ifstream in{file, std::ios::binary};
    if (!in) {
        error = std::format("cannot open {}", file.string());
        return std::nullopt;
    }
    const std::string text{std::istreambuf_iterator<char>{in}, {}};
    Plan plan;
    std::vector<RouteError> errors;
    if (!parse_plan(text, plan, errors)) {
        error.clear();
        for (const RouteError& e : errors) {
            error += std::format("{}{}:{}: {}", error.empty() ? "" : "\n", file.string(), e.line,
                                 e.message);
        }
        return std::nullopt;
    }
    if (plan.route.empty()) {
        error = std::format("{}: no steerpoint in it", file.string());
        return std::nullopt;
    }
    return plan;
}

std::string format_plan(const Plan& plan) {
    std::string text = "# Viper route, format 1\n";
    const Flight& f = plan.flight;
    if (f != Flight{}) {
        text += "flight";
        if (f.takeoff_s) {
            text += std::format(" takeoff={}", clock_text(*f.takeoff_s));
        }
        if (f.wind) {
            text += std::format(" wind={}/{}", f.wind->from_deg, f.wind->knots);
        }
        if (f.stores) {
            text += std::format(" stores={}", core::quoted(*f.stores));
        }
        text += '\n';
    }
    for (const Steerpoint& s : plan.route) {
        text += std::format("steerpoint {} {} alt={}", s.lat_deg, s.lon_deg, s.altitude_ft);
        if (s.speed_kt) {
            text += std::format(" speed={}", *s.speed_kt);
        }
        if (s.time_s) {
            text += std::format(" time={}", clock_text(*s.time_s));
        }
        for (const auto& [kind, name] : kKinds) {
            if (kind == s.kind && kind != Steerpoint::Kind::Turn) {
                text += std::format(" kind={}", name);
            }
        }
        if (!s.name.empty()) {
            text += std::format(" name={}", core::quoted(s.name));
        }
        text += '\n';
    }
    return text;
}

std::string set_value(Steerpoint& s, std::string_view key, std::string_view value) {
    Steerpoint changed = s;
    const bool speed = key == "speed";
    if (speed || key == "time") {
        changed.speed_kt.reset();
        changed.time_s.reset();
    }
    if (!value.empty() || (!speed && key != "time")) {
        bool has_altitude = false;
        std::string problem = set(changed, {std::string{key}, writable(value)}, has_altitude);
        if (!problem.empty()) {
            return problem;
        }
    }
    s = std::move(changed);
    return "";
}

std::string set_value(Flight& f, std::string_view key, std::string_view value) {
    Flight changed = f;
    std::string problem = set(changed, {std::string{key}, writable(value)});
    if (problem.empty()) {
        f = std::move(changed);
    }
    return problem;
}

std::string clock_text(double seconds) {
    const long long all = std::llround(seconds);
    const long long s = (all % kDay + kDay) % kDay;
    return std::format("{:02}:{:02}:{:02}", s / 3600, s / 60 % 60, s % 60);
}

}  // namespace viper::mission
