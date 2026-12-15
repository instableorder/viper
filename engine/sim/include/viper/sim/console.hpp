// The tuning console's command language (M2). UI-free: the ImGui window, the
// headless --console-script option and tests all drive the same object.
//
// Built-in commands:
//   help                    list commands
//   list [filter]           tunables with value, default, range and unit
//   get <name>              one tunable
//   set <name> <value>      change a tunable from the next tick on
//   reset <name>|all        back to the default
//   tick                    current tick and sim time
//   hash                    current state hash
//
// Changes never touch the world directly: `set` submits a SetTunable command
// stamped with the next tick, so it is in the command log and replays
// identically (DR-02). Apps add their own commands (save, load, pause,
// timescale, quit) with add_command().
#pragma once

#include <viper/sim/world.hpp>

#include <functional>
#include <map>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace viper::sim {

class Console {
public:
    using Output = std::vector<std::string>;
    using Handler = std::function<void(std::span<const std::string_view> args, Output& out)>;

    explicit Console(World& world);

    // Run one line; returns what the console prints. Also logged under "console".
    Output execute(std::string_view line);

    void add_command(std::string name, std::string usage, Handler handler);

    // Names (commands and tunables) starting with `prefix`, for tab completion.
    [[nodiscard]] std::vector<std::string> complete(std::string_view prefix) const;

    [[nodiscard]] const std::vector<std::string>& history() const noexcept { return history_; }

private:
    struct Entry {
        std::string usage;
        Handler handler;
    };

    void add_builtins();
    [[nodiscard]] std::string describe(std::uint32_t index) const;

    World& world_;
    std::map<std::string, Entry, std::less<>> commands_;
    std::vector<std::string> history_;
};

// Split on whitespace.
[[nodiscard]] std::vector<std::string_view> split_words(std::string_view line);

// Locale-independent number parsing (std::from_chars): "1.5", "-2e3".
[[nodiscard]] bool parse_double(std::string_view text, double& out) noexcept;

}  // namespace viper::sim
