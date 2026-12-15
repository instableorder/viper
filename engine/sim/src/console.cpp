#include <viper/core/log.hpp>
#include <viper/sim/console.hpp>

#include <charconv>
#include <format>
#include <system_error>

namespace viper::sim {

std::vector<std::string_view> split_words(std::string_view line) {
    std::vector<std::string_view> words;
    std::size_t i = 0;
    while (i < line.size()) {
        while (i < line.size() && (line[i] == ' ' || line[i] == '\t')) {
            ++i;
        }
        const std::size_t start = i;
        while (i < line.size() && line[i] != ' ' && line[i] != '\t') {
            ++i;
        }
        if (i > start) {
            words.push_back(line.substr(start, i - start));
        }
    }
    return words;
}

bool parse_double(std::string_view text, double& out) noexcept {
    double v = 0.0;
    const auto [ptr, ec] = std::from_chars(text.data(), text.data() + text.size(), v);
    if (ec != std::errc{} || ptr != text.data() + text.size()) {
        return false;
    }
    out = v;
    return true;
}

Console::Console(World& world) : world_(world) {
    add_builtins();
}

void Console::add_command(std::string name, std::string usage, Handler handler) {
    commands_.insert_or_assign(std::move(name), Entry{std::move(usage), std::move(handler)});
}

std::string Console::describe(std::uint32_t index) const {
    const Tunables& t = world_.tunables();
    const TunableSpec& s = t.spec(index);
    return std::format("{} = {:g} {}(default {:g}, range {:g} to {:g}){}{}", s.name, t.value(index),
                       s.unit.empty() ? "" : s.unit + " ", s.default_value, s.min, s.max,
                       s.description.empty() ? "" : ": ", s.description);
}

void Console::add_builtins() {
    add_command("help", "help", [this](std::span<const std::string_view>, Output& out) {
        for (const auto& [name, entry] : commands_) {
            out.push_back("  " + entry.usage);
        }
    });

    add_command("list", "list [filter]",
                [this](std::span<const std::string_view> args, Output& out) {
                    const Tunables& t = world_.tunables();
                    const std::string_view filter = args.empty() ? std::string_view{} : args[0];
                    for (std::uint32_t i = 0; i < t.size(); ++i) {
                        if (filter.empty() || t.spec(i).name.find(filter) != std::string::npos) {
                            out.push_back(describe(i));
                        }
                    }
                    if (out.empty()) {
                        out.emplace_back("no tunables match");
                    }
                });

    add_command("get", "get <name>", [this](std::span<const std::string_view> args, Output& out) {
        if (args.size() != 1) {
            out.emplace_back("usage: get <name>");
            return;
        }
        if (const auto i = world_.tunables().find(args[0])) {
            out.push_back(describe(*i));
        } else {
            out.push_back(std::format("no tunable '{}'", args[0]));
        }
    });

    add_command(
        "set", "set <name> <value>", [this](std::span<const std::string_view> args, Output& out) {
            double v = 0.0;
            if (args.size() != 2 || !parse_double(args[1], v)) {
                out.emplace_back("usage: set <name> <value>");
                return;
            }
            const auto i = world_.tunables().find(args[0]);
            if (!i) {
                out.push_back(std::format("no tunable '{}'", args[0]));
                return;
            }
            const TunableSpec& s = world_.tunables().spec(*i);
            if (v < s.min || v > s.max) {
                out.push_back(std::format("{} is outside {:g} to {:g}; clamped", v, s.min, s.max));
            }
            const Command c{world_.tick(), command_type::kSetTunable, *i, v};
            if (world_.submit(c)) {
                out.push_back(std::format("{} -> {:g} at tick {}", s.name, v, c.tick));
            } else {
                out.emplace_back("command rejected");
            }
        });

    add_command(
        "reset", "reset <name>|all", [this](std::span<const std::string_view> args, Output& out) {
            if (args.size() != 1) {
                out.emplace_back("usage: reset <name>|all");
                return;
            }
            const Tunables& t = world_.tunables();
            if (args[0] == "all") {
                for (std::uint32_t i = 0; i < t.size(); ++i) {
                    (void)world_.submit({world_.tick(), command_type::kResetTunable, i, 0.0});
                }
                out.push_back(
                    std::format("all {} tunables reset at tick {}", t.size(), world_.tick()));
                return;
            }
            if (const auto i = t.find(args[0])) {
                (void)world_.submit({world_.tick(), command_type::kResetTunable, *i, 0.0});
                out.push_back(std::format("{} -> default {:g} at tick {}", t.spec(*i).name,
                                          t.spec(*i).default_value, world_.tick()));
            } else {
                out.push_back(std::format("no tunable '{}'", args[0]));
            }
        });

    add_command("tick", "tick", [this](std::span<const std::string_view>, Output& out) {
        out.push_back(
            std::format("tick {} ({:.3f} s sim time)", world_.tick(), seconds(world_.tick())));
    });

    add_command("hash", "hash", [this](std::span<const std::string_view>, Output& out) {
        out.push_back(
            std::format("tick {} state hash {:016x}", world_.tick(), world_.state_hash()));
    });
}

Console::Output Console::execute(std::string_view line) {
    Output out;
    const auto words = split_words(line);
    if (words.empty()) {
        return out;
    }
    history_.emplace_back(line);
    VIPER_LOG_INFO("console", "> {}", line);
    const auto it = commands_.find(words[0]);
    if (it == commands_.end()) {
        out.push_back(std::format("unknown command '{}' (try help)", words[0]));
    } else {
        it->second.handler(std::span{words}.subspan(1), out);
    }
    for (const std::string& s : out) {
        VIPER_LOG_INFO("console", "{}", s);
    }
    return out;
}

std::vector<std::string> Console::complete(std::string_view prefix) const {
    std::vector<std::string> names;
    for (const auto& [name, entry] : commands_) {
        if (name.starts_with(prefix)) {
            names.push_back(name);
        }
    }
    const Tunables& t = world_.tunables();
    for (std::uint32_t i = 0; i < t.size(); ++i) {
        if (t.spec(i).name.starts_with(prefix)) {
            names.push_back(t.spec(i).name);
        }
    }
    return names;
}

}  // namespace viper::sim
