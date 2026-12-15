// viper_det_replay: run a recorded command file through the determinism world
// headless and print the state hash every N ticks.
//
// Usage: viper_det_replay <input.cmd> [output.txt]
//
// Input format (text, integers only):
//   seed <u64>
//   ticks <u64>
//   hash_every <u64>
//   <tick> <throttle|pitch|roll> <value in thousandths>
// Lines starting with '#' are comments. Commands must be in tick order.
#include "det_world.hpp"

#include <charconv>
#include <cinttypes>
#include <cstdio>
#include <fstream>
#include <iostream>
#include <optional>
#include <sstream>
#include <string>
#include <string_view>
#include <vector>

namespace {

struct Script {
    std::uint64_t seed = 0;
    std::uint64_t ticks = 0;
    std::uint64_t hash_every = 1000;
    std::vector<viper::det::Command> commands;
};

template <typename T>
bool parse_int(std::string_view s, T& out) {
    const auto* first = s.data();
    const auto* last = s.data() + s.size();
    auto [ptr, ec] = std::from_chars(first, last, out);
    return ec == std::errc{} && ptr == last;
}

std::optional<Script> load(const char* path) {
    std::ifstream in{path};
    if (!in) {
        std::fprintf(stderr, "cannot open %s\n", path);
        return std::nullopt;
    }
    Script s;
    std::string line;
    int line_no = 0;
    viper::sim::Tick last_tick = 0;
    while (std::getline(in, line)) {
        ++line_no;
        if (!line.empty() && line.back() == '\r') {
            line.pop_back();
        }
        if (line.empty() || line.front() == '#') {
            continue;
        }
        std::istringstream fields{line};
        std::string a;
        std::string b;
        std::string c;
        fields >> a >> b >> c;
        bool ok = false;
        if (a == "seed") {
            ok = parse_int(b, s.seed);
        } else if (a == "ticks") {
            ok = parse_int(b, s.ticks);
        } else if (a == "hash_every") {
            ok = parse_int(b, s.hash_every) && s.hash_every > 0;
        } else {
            viper::det::Command cmd;
            ok = parse_int(a, cmd.tick) && parse_int(c, cmd.milli) && cmd.tick >= last_tick;
            if (b == "throttle") {
                cmd.kind = viper::det::CommandKind::Throttle;
            } else if (b == "pitch") {
                cmd.kind = viper::det::CommandKind::Pitch;
            } else if (b == "roll") {
                cmd.kind = viper::det::CommandKind::Roll;
            } else {
                ok = false;
            }
            if (ok) {
                last_tick = cmd.tick;
                s.commands.push_back(cmd);
            }
        }
        if (!ok) {
            std::fprintf(stderr, "%s:%d: cannot parse '%s'\n", path, line_no, line.c_str());
            return std::nullopt;
        }
    }
    if (s.ticks == 0) {
        std::fprintf(stderr, "%s: 'ticks' missing or zero\n", path);
        return std::nullopt;
    }
    return s;
}

}  // namespace

int main(int argc, char** argv) {
    if (argc < 2 || argc > 3) {
        std::fprintf(stderr, "usage: %s <input.cmd> [output.txt]\n", argv[0]);
        return 2;
    }
    const auto script = load(argv[1]);
    if (!script) {
        return 2;
    }

    std::ostringstream out;
    viper::det::World world{script->seed};
    std::size_t next = 0;
    while (world.tick() < script->ticks) {
        // Commands are stamped with the tick they apply to (DR-02).
        while (next < script->commands.size() && script->commands[next].tick == world.tick()) {
            world.apply(script->commands[next]);
            ++next;
        }
        world.step();
        if (world.tick() % script->hash_every == 0) {
            char buf[64];
            std::snprintf(buf, sizeof buf, "%" PRIu64 " %016" PRIx64 "\n", world.tick(),
                          world.hash());
            out << buf;
        }
    }

    if (argc == 3) {
        std::ofstream file{argv[2], std::ios::binary};
        file << out.str();
        if (!file) {
            std::fprintf(stderr, "cannot write %s\n", argv[2]);
            return 2;
        }
    } else {
        std::cout << out.str();
    }
    return 0;
}
