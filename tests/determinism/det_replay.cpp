// viper_det_replay: run a recorded command file through the engine's testbed
// world headless (the real World, ECS, registry, tunables and rate groups)
// and print the state hash every N ticks.
//
// Usage: viper_det_replay <input.cmd> [output.txt]
//
// Input format (text, integers only):
//   seed <u64>
//   ticks <u64>
//   hash_every <u64>
//   entities <u32>                         (optional, default 1000)
//   <tick> <throttle|pitch|roll> <value in thousandths>
//   <tick> tune <tunable name> <value in thousandths>
// Lines starting with '#' are comments. Commands must be in tick order.
//
// The drift variants (tests/CMakeLists.txt) compile the testbed with a
// perturbed summation order or with FP contraction allowed; their hashes must
// differ from this build's, which proves the check sees such drift.
#include <viper/sim/world.hpp>
#include <viper/testbed/testbed.hpp>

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

struct ScriptCommand {
    viper::sim::Tick tick = 0;
    std::string kind;  // throttle, pitch, roll or tune
    std::string tunable;
    std::int32_t milli = 0;
};

struct Script {
    std::uint64_t seed = 0;
    std::uint64_t ticks = 0;
    std::uint64_t hash_every = 1000;
    std::uint32_t entities = 1000;
    std::vector<ScriptCommand> commands;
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
        std::string d;
        fields >> a >> b >> c >> d;
        bool ok = false;
        if (a == "seed") {
            ok = parse_int(b, s.seed);
        } else if (a == "ticks") {
            ok = parse_int(b, s.ticks);
        } else if (a == "hash_every") {
            ok = parse_int(b, s.hash_every) && s.hash_every > 0;
        } else if (a == "entities") {
            ok = parse_int(b, s.entities) && s.entities > 0;
        } else {
            ScriptCommand cmd;
            cmd.kind = b;
            ok = parse_int(a, cmd.tick) && cmd.tick >= last_tick;
            if (b == "throttle" || b == "pitch" || b == "roll") {
                ok = ok && parse_int(c, cmd.milli) && d.empty();
            } else if (b == "tune") {
                cmd.tunable = c;
                ok = ok && !c.empty() && parse_int(d, cmd.milli);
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
    namespace sim = viper::sim;
    namespace testbed = viper::testbed;
    if (argc < 2 || argc > 3) {
        std::fprintf(stderr, "usage: %s <input.cmd> [output.txt]\n", argv[0]);
        return 2;
    }
    const auto script = load(argv[1]);
    if (!script) {
        return 2;
    }

    sim::World world{script->seed};
    testbed::setup(world, {.entities = script->entities});

    // Commands are stamped with the tick they apply to (DR-02).
    for (const ScriptCommand& sc : script->commands) {
        sim::Command c;
        c.tick = sc.tick;
        c.value = static_cast<double>(sc.milli) / 1000.0;
        if (sc.kind == "throttle") {
            c.type = testbed::command::kThrottle;
        } else if (sc.kind == "pitch") {
            c.type = testbed::command::kPitch;
        } else if (sc.kind == "roll") {
            c.type = testbed::command::kRoll;
        } else {
            const auto index = world.tunables().find(sc.tunable);
            if (!index) {
                std::fprintf(stderr, "unknown tunable '%s'\n", sc.tunable.c_str());
                return 2;
            }
            c.type = sim::command_type::kSetTunable;
            c.target = *index;
        }
        if (!world.submit(c)) {
            std::fprintf(stderr, "command at tick %" PRIu64 " rejected\n", c.tick);
            return 2;
        }
    }

    std::ostringstream out;
    while (world.tick() < script->ticks) {
        world.step();
        if (world.tick() % script->hash_every == 0) {
            char buf[64];
            std::snprintf(buf, sizeof buf, "%" PRIu64 " %016" PRIx64 "\n", world.tick(),
                          world.state_hash());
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
