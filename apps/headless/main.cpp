// viper_headless: the sim with no window (CI, tests, benchmarks, replays).
//
//   viper_headless [options]
//     --world W             testbed (default) or flight (the M6 F-16 world; use it
//                           also to replay recordings made with the viper app)
//     --date YYYY-MM-DDTHH:MM  with --world flight: the sim date at tick 0, UTC (sun,
//                           sensors; default 2026-10-15T18:30)
//     --data DIR            data directory for --world flight (default: the source tree's)
//     --entities N          testbed aircraft (default 1000)
//     --seed S              world seed (default 20261215)
//     --seconds S           sim seconds to run (default 60); or --ticks N
//     --realtime            pace to the wall clock at 400 Hz (default: as fast as possible)
//     --time-scale X        with --realtime: sim seconds per wall second (default 1)
//     --load FILE           start from a snapshot instead of a new world
//     --save FILE           write a snapshot at the end (or at --save-at TICK)
//     --save-at TICK
//     --record FILE         record the run (initial snapshot + commands + hashes)
//     --replay FILE         replay a recording and check every hash
//     --replay-continue     with --replay: do not stop at the first hash mismatch; feed
//                           the recorded commands to the end (how a changed flight
//                           model answers the same inputs)
//     --theatre DIR         with --world flight: fly over this baked theatre (replays
//                           default to the viper app's: $VIPER_THEATRE, else
//                           <cache dir>/out/nevada if baked, else data/terrain/nellis-test)
//     --no-terrain          with --world flight: flat ground, as viper --no-terrain
//     --altitude M --tas MS with --world flight: start in the air (metres above the
//                           ellipsoid, true airspeed m/s) instead of on the runway
//     --loadout S1,...,S9   with --world flight: external stores on stations 1 to 9 (- for
//                           none; kestrel, merlin, tank370), as viper --loadout
//     --store-weapon S=W    with --world flight: the store S (kestrel, merlin, tank370)
//                           launches the weapon W (a data/weapons codename, e.g.
//                           test_round) instead of the data's; repeatable. Test setup that
//                           recordings do not carry: replay with the same options.
//     --fight               with --world flight: with an AI bandit ahead
//     --bandit RANGE,ALTITUDE[,BEHAVIOUR]  with --fight: its place and behaviour, as viper
//                           --bandit
//     --wingman [N]         with --world flight and --altitude: N AI pilots beside the jet, as
//                           viper --wingman
//     --route FILE          with --world flight: load a route (viper/mission/route.hpp) into
//                           the jet
//     --check-route FILE    print the legs of a route (viper/mission/route.hpp) and whether the
//                           jet can fly them, and quit. --date is the take-off, --loadout the
//                           stores, unless the file says so. Exit code 1 if it cannot, or if the
//                           file has errors
//     --acmi FILE           with --world flight: write the flight as a Tacview ACMI file
//     --sound-out FILE      with --world flight: render the cockpit sound to a WAV file
//                           (48 kHz stereo, offline, no audio device)
//     --sound-tuning FILE   cockpit sound tuning (as saved by the viper app's F4 panel)
//     --sound-demo FILE     render the scripted 60 s demo flight's cockpit sound to a
//                           WAV file and quit (no sim)
//     --console-script FILE lines "<tick> <console command>", run when the sim reaches <tick>.
//                           With --world flight the stores commands: arm on|off, station N|next,
//                           release [COUNT]|up. A ripple of COUNT needs the trigger held: one
//                           `release COUNT` line, then `release up` once the last store is out.
//     --hashes FILE         write "<tick> <hash>" every sim second
//     --log-dir DIR         session log directory (default: per-user state dir)
//     --log-level LEVEL     console level: trace, debug, info, warn, error (default info)
//
// Exit code 0 on success, 1 on a failed replay or load, 2 on bad arguments.
#include <viper/audio/mixer.hpp>
#include <viper/audio/wav.hpp>
#include <viper/core/log.hpp>
#include <viper/fight/acmi_log.hpp>
#include <viper/fight/fight.hpp>
#include <viper/fight/flight_world.hpp>
#include <viper/flight/flight.hpp>
#include <viper/flight/route_check.hpp>
#include <viper/fm/f16.hpp>
#include <viper/platform/platform.hpp>
#include <viper/session/session.hpp>
#include <viper/sim/console.hpp>
#include <viper/sim/replay.hpp>
#include <viper/sim/snapshot.hpp>
#include <viper/sim/sun.hpp>
#include <viper/sim/world.hpp>
#include <viper/sound/cockpit_sound.hpp>
#include <viper/terrain/service.hpp>
#include <viper/terrain/theatre.hpp>
#include <viper/testbed/testbed.hpp>
#include <viper/world/components.hpp>

#include <charconv>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <exception>
#include <filesystem>
#include <format>
#include <fstream>
#include <iterator>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace {

namespace sim = viper::sim;
namespace platform = viper::platform;
namespace testbed = viper::testbed;
namespace flight = viper::flight;
namespace session = viper::session;
namespace fight = viper::fight;
using viper::core::LogLevel;

struct Options {
    bool flight = false;  // --world flight: the M6 F-16 world instead of the testbed
    std::string data_dir = VIPER_SOURCE_DATA_DIR;
    flight::Spawn begin;  // its time (--date), wind and stores (--loadout)
    std::uint32_t entities = 1000;
    std::uint64_t seed = 20261215;
    std::optional<sim::Tick> ticks;
    double seconds = 60.0;
    bool realtime = false;
    double time_scale = 1.0;
    std::string load;
    std::string save;
    std::optional<sim::Tick> save_at;
    std::string record;
    std::string replay;
    bool replay_continue = false;
    std::string theatre;
    bool no_terrain = false;
    double altitude = 0.0;
    double tas = 0.0;
    std::vector<std::pair<viper::fm::Store, std::string>> store_weapons;
    bool fight = false;
    fight::Setup bandit;
    int wingmen = 0;
    viper::mission::Route route;
    bool check_route = false;
    std::string acmi;
    std::string sound_out;
    std::string sound_tuning;
    std::string sound_demo;
    std::string console_script;
    std::string hashes;
    std::string log_dir;
    LogLevel log_level = LogLevel::Info;
};

template <typename T>
bool parse_number(std::string_view s, T& out) {
    const auto [ptr, ec] = std::from_chars(s.data(), s.data() + s.size(), out);
    return ec == std::errc{} && ptr == s.data() + s.size();
}

// "kestrel", "merlin" or "tank370".
std::optional<viper::fm::Store> store_by_name(std::string_view name) {
    for (std::size_t k = 1; k < viper::fm::kStoreKinds; ++k) {
        const auto store = static_cast<viper::fm::Store>(k);
        if (name == viper::fm::store_name(store)) {
            return store;
        }
    }
    return std::nullopt;
}

std::optional<Options> parse_args(int argc, char** argv) {
    Options o;
    for (int i = 1; i < argc; ++i) {
        const std::string_view a = argv[i];
        const auto value = [&]() -> std::string_view {
            if (i + 1 >= argc) {
                std::fprintf(stderr, "%s needs a value\n", argv[i]);
                return {};
            }
            return argv[++i];
        };
        bool ok = true;
        if (a == "--world") {
            const std::string_view w = value();
            ok = w == "flight" || w == "testbed";
            o.flight = w == "flight";
        } else if (a == "--data") {
            o.data_dir = value();
        } else if (a == "--entities") {
            ok = parse_number(value(), o.entities) && o.entities > 0;
        } else if (a == "--date") {
            const auto d = sim::parse_utc_days(value());
            ok = d.has_value();
            o.begin.epoch_days = d.value_or(o.begin.epoch_days);
        } else if (a == "--seed") {
            ok = parse_number(value(), o.seed);
        } else if (a == "--seconds") {
            ok = parse_number(value(), o.seconds) && o.seconds > 0.0;
        } else if (a == "--ticks") {
            sim::Tick t = 0;
            ok = parse_number(value(), t);
            o.ticks = t;
        } else if (a == "--realtime") {
            o.realtime = true;
        } else if (a == "--time-scale") {
            ok = parse_number(value(), o.time_scale) && o.time_scale > 0.0;
        } else if (a == "--load") {
            o.load = value();
        } else if (a == "--save") {
            o.save = value();
        } else if (a == "--save-at") {
            sim::Tick t = 0;
            ok = parse_number(value(), t);
            o.save_at = t;
        } else if (a == "--record") {
            o.record = value();
        } else if (a == "--replay") {
            o.replay = value();
        } else if (a == "--replay-continue") {
            o.replay_continue = true;
        } else if (a == "--sound-out") {
            o.sound_out = value();
        } else if (a == "--sound-tuning") {
            o.sound_tuning = value();
        } else if (a == "--sound-demo") {
            o.sound_demo = value();
        } else if (a == "--theatre") {
            o.theatre = value();
        } else if (a == "--no-terrain") {
            o.no_terrain = true;
        } else if (a == "--altitude") {
            ok = parse_number(value(), o.altitude) && o.altitude >= 0.0;
        } else if (a == "--tas") {
            ok = parse_number(value(), o.tas) && o.tas >= 0.0;
        } else if (a == "--loadout") {
            const auto loadout = viper::fm::parse_loadout(value());
            ok = loadout.has_value();
            o.begin.loadout = loadout.value_or(o.begin.loadout);
        } else if (a == "--store-weapon") {
            const std::string_view v = value();
            const auto eq = v.find('=');
            const auto store =
                eq == std::string_view::npos ? std::nullopt : store_by_name(v.substr(0, eq));
            ok = store.has_value() && eq + 1 < v.size();
            if (ok) {
                o.store_weapons.emplace_back(*store, std::string{v.substr(eq + 1)});
            }
        } else if (a == "--fight") {
            o.fight = true;
        } else if (a == "--bandit") {
            const std::optional<fight::Setup> bandit = fight::parse_bandit(value());
            ok = bandit.has_value();
            o.bandit = bandit.value_or(o.bandit);
        } else if (a == "--wingman") {
            o.wingmen = 1;
            if (i + 1 < argc && parse_number(std::string_view{argv[i + 1]}, o.wingmen)) {
                ++i;
            }
            ok = o.wingmen >= 1 && o.wingmen <= fight::kMostWingmen;
        } else if (a == "--route" || a == "--check-route") {
            std::string error;
            const auto plan = viper::mission::load_plan(value(), error);
            if (plan) {
                error = flight::set_conditions(o.begin, plan->flight);
            }
            if (!plan || !error.empty()) {
                std::fprintf(stderr, "%s\n", error.c_str());
                return std::nullopt;
            }
            o.route = plan->route;
            o.check_route = a == "--check-route";
        } else if (a == "--acmi") {
            o.acmi = value();
        } else if (a == "--console-script") {
            o.console_script = value();
        } else if (a == "--hashes") {
            o.hashes = value();
        } else if (a == "--log-dir") {
            o.log_dir = value();
        } else if (a == "--log-level") {
            ok = viper::core::parse_log_level(value(), o.log_level);
        } else if (a == "--help" || a == "-h") {
            std::fprintf(stderr, "see apps/headless/main.cpp for options\n");
            return std::nullopt;
        } else {
            std::fprintf(stderr, "unknown option %s\n", argv[i]);
            ok = false;
        }
        if (!ok) {
            std::fprintf(stderr, "bad value for %s\n", argv[i]);
            return std::nullopt;
        }
    }
    return o;
}

struct ScriptLine {
    sim::Tick tick = 0;
    std::string command;
};

bool load_console_script(const std::string& path, std::vector<ScriptLine>& out) {
    std::ifstream in{path};
    if (!in) {
        VIPER_LOG_ERROR("headless", "cannot open console script {}", path);
        return false;
    }
    std::string line;
    int no = 0;
    while (std::getline(in, line)) {
        ++no;
        if (!line.empty() && line.back() == '\r') {
            line.pop_back();
        }
        if (line.empty() || line.front() == '#') {
            continue;
        }
        const auto space = line.find(' ');
        ScriptLine s;
        if (space == std::string::npos ||
            !parse_number(std::string_view{line}.substr(0, space), s.tick)) {
            VIPER_LOG_ERROR("headless", "{}:{}: expected '<tick> <command>'", path, no);
            return false;
        }
        s.command = line.substr(space + 1);
        out.push_back(std::move(s));
    }
    return true;
}

// The theatre a flight world flies over: --theatre, or for a replay the
// viper app's default (so recordings made with it replay as flown).
std::filesystem::path theatre_dir(const Options& o, bool replaying) {
    if (o.no_terrain) {
        return {};
    }
    if (!o.theatre.empty()) {
        return o.theatre;
    }
    if (!replaying) {
        return {};
    }
    if (const char* env = std::getenv("VIPER_THEATRE"); env != nullptr && *env != 0) {
        return env;
    }
    if (std::error_code ec;
        std::filesystem::exists(platform::cache_dir() / "out" / "nevada" / "theatre.vtx", ec)) {
        return platform::cache_dir() / "out" / "nevada";
    }
    return std::filesystem::path{o.data_dir} / "terrain" / "nellis-test";
}

// How a new flight begins: on the Nellis runway, or above it with --altitude.
fight::Start start_of(const Options& o, const viper::terrain::EnvironmentService* ground) {
    fight::Start start;
    start.seed = o.seed;
    flight::Spawn& spawn = start.spawn;
    spawn = o.begin;
    spawn.altitude = o.altitude;
    spawn.tas = o.tas;
    if (ground != nullptr) {
        const sim::Angle latitude = sim::degrees(spawn.lat_deg);
        const sim::Angle longitude = sim::degrees(spawn.lon_deg);
        spawn.elevation = ground->height(latitude, longitude);
        start.geoid_undulation = ground->geoid_undulation(latitude, longitude);
    }
    start.route = o.route;
    if (o.fight) {
        start.bandit = o.bandit;
    }
    start.wingmen = o.wingmen;
    return start;
}

// The cockpit sound rendered offline, one 400 Hz tick (120 frames) at a time.
struct SoundCapture {
    viper::sound::CockpitSound cockpit;
    viper::audio::Mixer mixer;
    std::vector<float> samples;
    std::string path;

    SoundCapture(std::string out, const std::string& tuning_file) : path(std::move(out)) {
        viper::sound::CockpitTuning t;
        if (!tuning_file.empty() && !viper::sound::load_tuning(tuning_file, t)) {
            VIPER_LOG_WARN("sound", "cannot read {}; default tuning", tuning_file);
        }
        cockpit.set_tuning(t);
        mixer.add(cockpit);
    }
    void tick(const viper::sound::CockpitInput& in) {
        constexpr std::size_t kFrames =
            static_cast<std::size_t>(viper::audio::kSampleRate) / sim::kBaseRateHz;
        cockpit.submit(in);
        const std::size_t at = samples.size();
        samples.resize(at + kFrames * viper::audio::kChannels, 0.0F);
        mixer.render(samples.data() + at, kFrames);
    }
    bool write() const {
        if (!viper::audio::write_wav(path, samples, viper::audio::kChannels,
                                     static_cast<int>(viper::audio::kSampleRate))) {
            VIPER_LOG_ERROR("sound", "cannot write {}", path);
            return false;
        }
        VIPER_LOG_INFO("sound", "wrote {:.1f} s of cockpit sound to {}",
                       static_cast<double>(samples.size()) /
                           (viper::audio::kChannels * viper::audio::kSampleRate),
                       path);
        return true;
    }
};

int run_sound_demo(const Options& o) {
    SoundCapture cap{o.sound_demo, o.sound_tuning};
    const auto ticks = static_cast<int>(viper::sound::kDemoSeconds * sim::kBaseRateHz);
    for (int k = 0; k < ticks; ++k) {
        cap.tick(viper::sound::demo_profile(static_cast<double>(k) * sim::kTickSeconds));
    }
    return cap.write() ? 0 : 1;
}

int run_check_route(const Options& o) {
    namespace mission = viper::mission;
    const flight::Spawn spawn = start_of(o, nullptr).spawn;
    flight::RouteCheck check;
    try {
        check = flight::check_route(
            o.route, spawn, viper::fm::F16Data::load(std::filesystem::path{o.data_dir} / "fm"));
    } catch (const std::exception& e) {
        VIPER_LOG_ERROR("headless", "cannot read the flight model: {}", e.what());
        return 1;
    }
    const double begin_s = flight::seconds_of_day(spawn);
    std::printf(" #  %-10s  ALT FT    KT   HDG     NM  TOS\n", "STPT");
    for (std::size_t i = 0; i < o.route.size(); ++i) {
        const mission::Steerpoint& s = o.route[i];
        std::string leg(18, ' ');
        double arrival = begin_s;
        if (i > 0) {
            const mission::Leg& l = check.table.legs[i - 1];
            leg = std::format("{:4.0f}   {:03.0f}  {:5.1f}", l.speed_kt,
                              std::fmod(std::round(l.way.course_deg), 360.0), l.way.distance_nm);
            arrival += l.arrival_s;
        }
        std::printf("%2zu  %-10s  %6.0f  %s  %s\n", i + 1, s.name.c_str(), s.altitude_ft,
                    leg.c_str(), mission::clock_text(arrival).c_str());
    }
    bool good = true;
    for (const flight::Remark& r : check.remarks) {
        std::printf("%s%s\n", r.warning ? "WARNING: " : "", r.text.c_str());
        good = good && !r.warning;
    }
    return good ? 0 : 1;
}

// Launch, burnout, impact, burst and destruction as the presentation sees them.
const char* event_name(sim::EventKind k) {
    switch (k) {
        case sim::EventKind::Launch: return "Launch";
        case sim::EventKind::Burnout: return "Burnout";
        case sim::EventKind::GroundImpact: return "GroundImpact";
        case sim::EventKind::Destroyed: return "Destroyed";
        case sim::EventKind::Burst: return "Burst";
        case sim::EventKind::DecoyReleased: return "DecoyReleased";
    }
    return "event";
}

// --world flight: the world over its theatre, and what the run tells about it.
struct FlightRun {
    viper::terrain::Theatre theatre;
    std::unique_ptr<viper::terrain::EnvironmentService> ground;  // null: flat
    std::vector<flight::StoreWeapon> replace;                    // --store-weapon
    std::unique_ptr<fight::FlightWorld> flying;
    std::unique_ptr<fight::AcmiLog> acmi;
    std::unique_ptr<SoundCapture> sound;
    std::uint8_t last_refusal = 0;

    // Without a flight yet. `dir`: the theatre, empty for flat ground.
    bool open(sim::World& world, const Options& o, const std::filesystem::path& dir) {
        if (!dir.empty()) {
            std::string error;
            if (!theatre.open(dir, error)) {
                VIPER_LOG_ERROR("headless", "cannot open theatre {}: {}", dir.string(), error);
                return false;
            }
            ground = std::make_unique<viper::terrain::EnvironmentService>(theatre);
            VIPER_LOG_INFO("headless", "flying over theatre {}", dir.string());
        }
        for (const auto& [store, weapon] : o.store_weapons) {
            replace.push_back({store, weapon});
        }
        try {
            flying = std::make_unique<fight::FlightWorld>(world, o.data_dir, ground.get(), replace);
        } catch (const std::exception& e) {
            VIPER_LOG_ERROR("headless", "cannot set up the flight world: {}", e.what());
            return false;
        }
        return true;
    }

    // Once the flight is loaded: the files to write about it.
    bool open_files(const sim::World& world, const Options& o) {
        if (!o.acmi.empty()) {
            acmi = std::make_unique<fight::AcmiLog>(o.acmi, world, *flying);
            if (!acmi->ok()) {
                VIPER_LOG_ERROR("headless", "cannot write {}", o.acmi);
                return false;
            }
        }
        if (!o.sound_out.empty()) {
            sound = std::make_unique<SoundCapture>(o.sound_out, o.sound_tuning);
        }
        return true;
    }

    void after_tick(const sim::World& world) {
        std::vector<sim::PresentationEvent> events;
        flying->session.drain_events(world, events);
        for (const sim::PresentationEvent& e : events) {
            VIPER_LOG_INFO("headless", "event {} at tick {}: entity {}", event_name(e.kind), e.tick,
                           e.entity);
        }
        const flight::JetView jet = flying->session.flight.view(world);
        if (jet.refusal != 0 && jet.refusal != last_refusal) {
            VIPER_LOG_INFO("stores", "release refused: {}", flight::refusal_name(jet.refusal));
        }
        last_refusal = jet.refusal;
        if (sound) {
            sound->tick(viper::sound::cockpit_input(jet));
        }
        if (acmi) {
            acmi->sample(world, *flying, jet);
        }
    }
};

int run_replay(const Options& o) {
    sim::Recording rec;
    std::string error;
    if (!sim::load_recording_file(o.replay, rec, error)) {
        VIPER_LOG_ERROR("replay", "{}", error);
        return 1;
    }
    if (rec.platform != platform::platform_tag()) {
        VIPER_LOG_WARN("replay",
                       "recorded on {}, replaying on {}: bit identity is only promised "
                       "on the same platform (DR-02)",
                       rec.platform, platform::platform_tag());
    }
    sim::World world{0};
    FlightRun run;
    if (o.flight) {
        if (!run.open(world, o, theatre_dir(o, true))) {
            return 1;
        }
        // Refuse a recording of another weapon library, or from a build with
        // other component versions (before the stores' controls, say), with
        // the reason, before the replay runs into a missing weapon type.
        // (sim::replay applies rec.initial again; this first load is the
        // early check.)
        const sim::LoadResult checked = run.flying->session.load_snapshot(world, rec.initial);
        if (!checked.ok) {
            VIPER_LOG_ERROR("replay", "cannot replay {}: {}", o.replay, checked.error);
            return 1;
        }
        if (!run.open_files(world, o)) {
            return 1;
        }
    } else {
        testbed::register_types(world);
    }
    const std::uint64_t t0 = platform::monotonic_ns();
    const sim::ReplayResult r = sim::replay(
        world, rec, 0,
        [&](const sim::World& w) {
            if (run.flying) {
                run.after_tick(w);
            }
        },
        o.replay_continue);
    const double wall = static_cast<double>(platform::monotonic_ns() - t0) * 1e-9;
    if (!r.ok && o.replay_continue && r.end_tick >= rec.end_tick) {
        VIPER_LOG_WARN("replay", "{}; commands replayed to tick {} without checking", r.error,
                       r.end_tick);
        return run.sound && !run.sound->write() ? 1 : 0;
    }
    if (!r.ok) {
        VIPER_LOG_ERROR("replay", "FAILED: {}", r.error);
        return 1;
    }
    VIPER_LOG_INFO("replay", "OK: ticks {} to {}, {} hashes checked, final hash {:016x}, {:.2f} s",
                   r.start_tick, r.end_tick, r.hashes_checked, r.final_hash, wall);
    if (run.sound && !run.sound->write()) {
        return 1;
    }
    std::printf("final_hash=%016llx\n", static_cast<unsigned long long>(r.final_hash));
    return 0;
}

}  // namespace

int main(int argc, char** argv) {
    const auto parsed = parse_args(argc, argv);
    if (!parsed) {
        return 2;
    }
    const Options& o = *parsed;

    platform::SessionOptions so;
    so.app_name = "viper-headless";
    so.log_dir = o.log_dir;
    so.console_level = o.log_level;
    so.args.assign(argv, argv + argc);
    const platform::Session session{so};

    if (o.check_route) {
        return run_check_route(o);
    }
    if (!o.flight && o.replay.empty() &&
        (o.altitude != 0.0 || o.tas != 0.0 || o.begin.loadout != flight::Spawn{}.loadout ||
         !o.store_weapons.empty() || o.fight || !o.route.empty())) {
        VIPER_LOG_WARN(
            "headless",
            "--altitude/--tas/--loadout/--store-weapon/--fight/--route need --world flight; "
            "ignored");
    }

    if (!o.sound_demo.empty()) {
        return run_sound_demo(o);
    }
    if (!o.sound_out.empty() && !o.flight) {
        VIPER_LOG_ERROR("headless", "--sound-out needs --world flight");
        return 2;
    }
    if (!o.replay.empty()) {
        return run_replay(o);
    }

    sim::World world{o.seed};
    FlightRun run;
    sim::LoadResult begun;
    if (!o.flight && o.load.empty()) {
        testbed::setup(world, {.entities = o.entities});
        begun.ok = true;
    } else if (!o.flight) {
        testbed::register_types(world);
        begun = sim::load_snapshot_file(world, o.load);
    } else if (!run.open(world, o, theatre_dir(o, false))) {
        return 1;
    } else if (o.load.empty()) {
        begun = run.flying->session.load_snapshot(
            world, fight::start_state(start_of(o, run.ground.get()), o.data_dir, run.ground.get(),
                                      run.replace));
    } else {
        VIPER_LOG_WARN("headless", "--load: the ground is the theatre given, if any");
        begun = run.flying->session.load_snapshot_file(world, o.load);
    }
    if (!begun.ok) {
        VIPER_LOG_ERROR("headless", "cannot start {}: {}",
                        o.load.empty() ? "the flight" : o.load.c_str(), begun.error);
        return 1;
    }
    VIPER_LOG_INFO("headless", "{} world: seed {}, tick {}, {} entities, hash {:016x}",
                   o.flight ? "flight" : "testbed", world.seed(), world.tick(),
                   world.ecs().alive_count(), world.state_hash());
    if (run.flying && !run.open_files(world, o)) {
        return 1;
    }

    sim::Console console{world};

    // weapons.reload: load data/weapons again and compare it with the running
    // world's library. Nothing is swapped into the world (see weapons_reload).
    console.add_command(
        "weapons.reload", "weapons.reload: load data/weapons again and compare it with the world's",
        [&](std::span<const std::string_view>, sim::Console::Output& out) {
            session::weapons_reload(o.data_dir, run.flying ? &run.flying->session.library : nullptr,
                                    out);
        });
    if (run.flying) {
        run.flying->session.add_console_commands(console, world);
    }
    std::vector<ScriptLine> script;
    if (!o.console_script.empty() && !load_console_script(o.console_script, script)) {
        return 2;
    }
    std::size_t next_script = 0;

    std::unique_ptr<sim::Recorder> recorder;
    if (!o.record.empty()) {
        recorder = std::make_unique<sim::Recorder>(world, platform::platform_tag());
    }

    std::unique_ptr<std::ofstream> hash_file;
    if (!o.hashes.empty()) {
        hash_file = std::make_unique<std::ofstream>(o.hashes, std::ios::binary);
    }

    const sim::Tick end =
        world.tick() +
        (o.ticks ? *o.ticks : static_cast<sim::Tick>(o.seconds * sim::kBaseRateHz + 0.5));
    platform::RunProfiler profiler{5.0};
    platform::FixedStepClock pacer;
    pacer.set_time_scale(o.time_scale);
    std::uint64_t last_ns = platform::monotonic_ns();
    VIPER_LOG_INFO("headless", "running to tick {} ({}){}", end,
                   o.realtime ? "real time" : "as fast as possible",
                   o.time_scale != 1.0 ? std::format(" at {}x", o.time_scale) : std::string{});

    const auto one_tick = [&] {
        while (next_script < script.size() && script[next_script].tick <= world.tick()) {
            (void)console.execute(script[next_script].command);
            ++next_script;
        }
        const std::uint64_t t0 = platform::monotonic_ns();
        world.step();
        profiler.record_tick(platform::monotonic_ns() - t0);
        if (run.flying) {
            run.after_tick(world);
        }
        if (hash_file && world.tick() % sim::kBaseRateHz == 0) {
            *hash_file << std::format("{} {:016x}\n", world.tick(), world.state_hash());
        }
        if (o.save_at && world.tick() == *o.save_at && !o.save.empty()) {
            if (sim::save_snapshot_file(world, o.save)) {
                VIPER_LOG_INFO("headless", "saved {} at tick {}, hash {:016x}", o.save,
                               world.tick(), world.state_hash());
            } else {
                VIPER_LOG_ERROR("headless", "cannot write {}", o.save);
            }
        }
    };

    const std::uint64_t run_start = platform::monotonic_ns();
    while (world.tick() < end) {
        if (o.realtime) {
            const std::uint64_t now = platform::monotonic_ns();
            const auto adv = pacer.advance(now - last_ns);
            last_ns = now;
            profiler.record_dropped(adv.dropped);
            for (std::uint32_t i = 0; i < adv.ticks && world.tick() < end; ++i) {
                one_tick();
            }
            const std::uint64_t owed = pacer.pending_ns();
            const std::uint64_t until_next = pacer.tick_ns() - owed;
            platform::sleep_for_ns(until_next > 200'000 ? until_next - 100'000 : 0);
        } else {
            one_tick();
        }
        (void)profiler.maybe_report(platform::seconds_since_start());
    }
    profiler.report_now(platform::seconds_since_start());
    const double wall = static_cast<double>(platform::monotonic_ns() - run_start) * 1e-9;

    if (!o.save.empty() && !o.save_at) {
        if (!sim::save_snapshot_file(world, o.save)) {
            VIPER_LOG_ERROR("headless", "cannot write {}", o.save);
            return 1;
        }
        VIPER_LOG_INFO("headless", "saved {} at tick {}", o.save, world.tick());
    }
    if (recorder) {
        const sim::Recording rec = recorder->finish();
        if (!sim::save_recording_file(rec, o.record)) {
            VIPER_LOG_ERROR("headless", "cannot write {}", o.record);
            return 1;
        }
        VIPER_LOG_INFO("headless", "recorded {} commands and {} hashes to {}", rec.commands.size(),
                       rec.hashes.size(), o.record);
    }

    if (run.sound && !run.sound->write()) {
        return 1;
    }

    const std::uint64_t h = world.state_hash();
    VIPER_LOG_INFO("headless", "done: tick {}, {:.2f} s wall, final hash {:016x}", world.tick(),
                   wall, h);
    std::printf("final_hash=%016llx\n", static_cast<unsigned long long>(h));
    return 0;
}
