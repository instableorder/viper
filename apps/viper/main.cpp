// viper: the windowed app. M6: the F-16 flight world flown with a HOTAS or
// the keyboard, with the binding screen; the numbers are shown in the debug
// overlay until M5 draws the world and the HUD. --testbed runs the M2 world.
//
// Threads: the sim runs on its own thread (platform::SimThread), woken for
// every 400 Hz tick whatever the frame rate. It reads the joysticks itself
// (SDL_UpdateJoysticks, then the joystick events) right before each tick, so
// an axis move reaches the flight controls within one tick (2.5 ms). The main
// thread pumps the window and keyboard events, and renders. One mutex guards
// the world, the input state and the stats; the main thread holds it to handle
// events and to build the overlay and the debug UI, never across a present.
//
//   viper [options]
//     --testbed            the M2 testbed world (1,000 dummy aircraft) instead
//     --data DIR           data directory (default: the source tree's data/)
//     --bindings FILE      bindings file (default: <config dir>/bindings.txt)
//     --entities N         testbed aircraft (default 1000)
//     --seed S             world seed (default 20261215)
//     --load FILE          start from a snapshot
//     --record FILE        record the session; written on quit
//     --video-driver NAME  wayland, x11 or windows (default: SDL's choice)
//     --validation         enable Vulkan validation layers (warnings go to the log)
//     --fullscreen         start in borderless fullscreen
//     --no-vsync           mailbox/immediate present instead of FIFO
//     --seconds S          quit after S wall seconds
//     --self-test          toggle fullscreen, resize, use the console, then quit;
//                          exit code 3 if any validation message was seen
//     --log-dir DIR, --log-level LEVEL   as viper_headless
//
// Keys: ` or F1 console, F11 or Alt+Enter fullscreen. Flight world: the
// bindings (defaults: arrows stick, Z/X rudder, Page Up/Down throttle, G gear,
// B speed brake, W wheel brakes, P pause, F2 binding screen). Testbed: Page
// Up/Down throttle, arrows pitch and roll, Pause pause. Console: help,
// set/get/reset tunables, save FILE, load FILE, pause, resume, timescale X,
// fullscreen, quit.
//
// Recordings of the flight world replay with
//   viper_headless --world flight --replay FILE
#include "binding_screen.hpp"

#include <viper/core/log.hpp>
#include <viper/core/profile.hpp>
#include <viper/flight/flight.hpp>
#include <viper/input/mapper.hpp>
#include <viper/input/sdl_input.hpp>
#include <viper/platform/platform.hpp>
#include <viper/platform/sim_thread.hpp>
#include <viper/platform/window.hpp>
#include <viper/render/renderer.hpp>
#include <viper/sim/console.hpp>
#include <viper/sim/geo.hpp>
#include <viper/sim/presentation.hpp>
#include <viper/sim/replay.hpp>
#include <viper/sim/snapshot.hpp>
#include <viper/sim/world.hpp>
#include <viper/testbed/testbed.hpp>

#include <SDL3/SDL.h>
#include <algorithm>
#include <array>
#include <charconv>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <format>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace {

namespace sim = viper::sim;
namespace platform = viper::platform;
namespace render = viper::render;
namespace testbed = viper::testbed;
namespace flight = viper::flight;
namespace input = viper::input;
using viper::core::LogLevel;

struct Options {
    bool testbed = false;
    std::string data_dir = VIPER_SOURCE_DATA_DIR;
    std::string bindings;
    std::uint32_t entities = 1000;
    std::uint64_t seed = 20261215;
    std::string load;
    std::string record;
    platform::WindowOptions window;
    platform::VulkanOptions vulkan;
    std::optional<double> seconds;
    bool self_test = false;
    std::string log_dir;
    LogLevel log_level = LogLevel::Info;
};

template <typename T>
bool parse_number(std::string_view s, T& out) {
    const auto [ptr, ec] = std::from_chars(s.data(), s.data() + s.size(), out);
    return ec == std::errc{} && ptr == s.data() + s.size();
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
        if (a == "--testbed") {
            o.testbed = true;
        } else if (a == "--data") {
            o.data_dir = value();
        } else if (a == "--bindings") {
            o.bindings = value();
        } else if (a == "--entities") {
            ok = parse_number(value(), o.entities) && o.entities > 0;
        } else if (a == "--seed") {
            ok = parse_number(value(), o.seed);
        } else if (a == "--load") {
            o.load = value();
        } else if (a == "--record") {
            o.record = value();
        } else if (a == "--video-driver") {
            o.window.video_driver = value();
        } else if (a == "--validation") {
            o.vulkan.validation = true;
        } else if (a == "--fullscreen") {
            o.window.fullscreen = true;
        } else if (a == "--no-vsync") {
            o.vulkan.vsync = false;
        } else if (a == "--seconds") {
            double s = 0.0;
            ok = parse_number(value(), s) && s > 0.0;
            o.seconds = s;
        } else if (a == "--self-test") {
            o.self_test = true;
        } else if (a == "--log-dir") {
            o.log_dir = value();
        } else if (a == "--log-level") {
            ok = viper::core::parse_log_level(value(), o.log_level);
        } else if (a == "--help" || a == "-h") {
            std::fprintf(stderr, "see apps/viper/main.cpp for options\n");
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

// Rolling numbers for the overlay, refreshed twice a second.
struct OverlayStats {
    double window_start = 0.0;
    std::uint64_t ticks = 0;
    std::uint64_t frames = 0;
    double tick_ms_sum = 0.0;
    double tick_ms_max = 0.0;
    double frame_ms_sum = 0.0;
    double frame_ms_max = 0.0;

    double ticks_per_s = 0.0;
    double fps = 0.0;
    double tick_ms = 0.0;
    double tick_ms_peak = 0.0;
    double frame_ms = 0.0;
    double frame_ms_peak = 0.0;

    void tick(double ms) {
        ++ticks;
        tick_ms_sum += ms;
        tick_ms_max = std::max(tick_ms_max, ms);
    }
    void frame(double ms) {
        ++frames;
        frame_ms_sum += ms;
        frame_ms_max = std::max(frame_ms_max, ms);
    }
    void update(double now) {
        const double span = now - window_start;
        if (span < 0.5) {
            return;
        }
        ticks_per_s = static_cast<double>(ticks) / span;
        fps = static_cast<double>(frames) / span;
        tick_ms = ticks > 0 ? tick_ms_sum / static_cast<double>(ticks) : 0.0;
        frame_ms = frames > 0 ? frame_ms_sum / static_cast<double>(frames) : 0.0;
        tick_ms_peak = tick_ms_max;
        frame_ms_peak = frame_ms_max;
        *this = OverlayStats{.window_start = now,
                             .ticks_per_s = ticks_per_s,
                             .fps = fps,
                             .tick_ms = tick_ms,
                             .tick_ms_peak = tick_ms_peak,
                             .frame_ms = frame_ms,
                             .frame_ms_peak = frame_ms_peak};
    }
};

// Input-to-tick latency (M6 acceptance: under 5 ms): from the SDL timestamp
// of the oldest input event a tick consumed to the start of that tick. On
// Linux SDL stamps joystick events with the kernel's event time, so this
// includes the wait until the sim thread reads the device. Also shown: how
// late the sim thread woke past its deadline (OS timer jitter).
struct LatencyStats {
    std::uint64_t count = 0;
    double sum_ms = 0.0;
    double max_ms = 0.0;
    double mean_shown = 0.0;
    double max_shown = 0.0;
    std::uint64_t count_shown = 0;
    double wake_late_mean_shown = 0.0;
    double wake_late_max_shown = 0.0;
    double window_start = 0.0;

    void add(double ms) {
        ++count;
        sum_ms += ms;
        max_ms = std::max(max_ms, ms);
    }
    // Every 5 s: publish and log the window, then start a new one. Call
    // with the sim thread's mutex held.
    void update(double now, platform::SimThread& sim_thread) {
        if (now - window_start < 5.0) {
            return;
        }
        const platform::SimThread::Stats wake = sim_thread.take_stats();
        if (wake.wakes > 0) {
            wake_late_mean_shown =
                static_cast<double>(wake.sum_late_ns) * 1e-6 / static_cast<double>(wake.wakes);
            wake_late_max_shown = static_cast<double>(wake.max_late_ns) * 1e-6;
        }
        if (count > 0) {
            mean_shown = sum_ms / static_cast<double>(count);
            max_shown = max_ms;
            count_shown = count;
            VIPER_LOG_INFO("input",
                           "latency event->tick: mean {:.2f} ms, max {:.2f} ms over {} ticks; "
                           "sim thread woke late by {:.3f} ms mean, {:.3f} ms max",
                           mean_shown, max_shown, count, wake_late_mean_shown, wake_late_max_shown);
        }
        *this = LatencyStats{.mean_shown = mean_shown,
                             .max_shown = max_shown,
                             .count_shown = count_shown,
                             .wake_late_mean_shown = wake_late_mean_shown,
                             .wake_late_max_shown = wake_late_max_shown,
                             .window_start = now};
    }
};

// SDL's joystick events (axis, ball, hat, buttons, added, removed, battery,
// update complete); the sim thread takes these, the main thread the rest.
constexpr Uint32 kFirstJoystickEvent = SDL_EVENT_JOYSTICK_AXIS_MOTION;
constexpr Uint32 kLastJoystickEvent = SDL_EVENT_GAMEPAD_AXIS_MOTION - 1;

std::string axis_text(double v) {
    return std::format("{:+.2f}", v);
}

// Steps of --self-test: (wall seconds, action). Covers the M2 acceptance
// checks that need a window: fullscreen both ways, resizes, the console;
// and, for M6, the binding screen.
enum class TestStep { FullscreenOn, FullscreenOff, Resize1, Resize2, Console, Bindings, Quit };

constexpr std::pair<double, TestStep> kSelfTest[] = {
    {1.0, TestStep::FullscreenOn}, {2.0, TestStep::FullscreenOff}, {2.6, TestStep::Resize1},
    {3.2, TestStep::Resize2},      {3.8, TestStep::Console},       {4.4, TestStep::Bindings},
    {5.2, TestStep::Quit},
};

}  // namespace

int main(int argc, char** argv) {
    const auto parsed = parse_args(argc, argv);
    if (!parsed) {
        return 2;
    }
    const Options& o = *parsed;

    platform::SessionOptions so;
    so.app_name = "viper";
    so.log_dir = o.log_dir;
    so.console_level = o.log_level;
    so.args.assign(argv, argv + argc);
    const platform::Session session{so};

    sim::World world{o.seed};
    std::unique_ptr<flight::Flight> game;
    if (!o.testbed) {
        game = std::make_unique<flight::Flight>(world, o.data_dir);
    }
    if (o.load.empty()) {
        if (game) {
            game->populate(world);
        } else {
            testbed::setup(world, {.entities = o.entities});
        }
    } else {
        if (!game) {
            testbed::register_types(world);
        }
        const sim::LoadResult r = sim::load_snapshot_file(world, o.load);
        if (!r.ok) {
            VIPER_LOG_ERROR("app", "cannot load {}: {}", o.load, r.error);
            return 1;
        }
    }
    VIPER_LOG_INFO("app", "{} world: seed {}, tick {}, {} entities", game ? "flight" : "testbed",
                   world.seed(), world.tick(), world.ecs().alive_count());

    platform::Window window{o.window};
    if (!window.ok()) {
        return 1;
    }
    platform::VulkanDevice device{window, o.vulkan};
    if (!device.ok()) {
        return 1;
    }
    std::unique_ptr<render::Renderer> renderer = std::make_unique<render::Renderer>(window, device);
    if (!renderer->ok()) {
        return 1;
    }

    // Input (flight world): devices -> mapper -> commands, once per tick.
    std::unique_ptr<input::SdlInput> devices;
    std::unique_ptr<input::Mapper> mapper;
    std::unique_ptr<input::CommandEmitter> emitter;
    std::unique_ptr<viper::app::BindingScreen> binding_screen;
    input::ControlFrame frame;
    std::uint64_t attached_generation = ~std::uint64_t{0};
    if (game) {
        devices = std::make_unique<input::SdlInput>();
        mapper = std::make_unique<input::Mapper>(flight::control_set());
        emitter = std::make_unique<input::CommandEmitter>(
            flight::control_set(), flight::command::kAxis, flight::command::kAction);
        const std::filesystem::path bindings_file = o.bindings.empty()
                                                        ? platform::config_dir() / "bindings.txt"
                                                        : std::filesystem::path{o.bindings};
        binding_screen =
            std::make_unique<viper::app::BindingScreen>(*mapper, *devices, bindings_file);
        binding_screen->load();
        attached_generation = devices->generation();
    }

    std::unique_ptr<sim::Recorder> recorder;
    if (!o.record.empty()) {
        recorder = std::make_unique<sim::Recorder>(world, platform::platform_tag());
    }

    // The sim thread; its body is set below and it starts right before the
    // main loop. Everything the body touches is guarded by its mutex.
    std::function<void(const platform::SimThread::Wake&)> sim_body;
    platform::SimThread sim_thread{[&](const platform::SimThread::Wake& w) { sim_body(w); }};
    platform::FixedStepClock& clock = sim_thread.clock();  // only with the mutex held
    sim::PresentationBuffer<testbed::PlayerView> player;
    sim::PresentationBuffer<flight::JetView> jet;
    const auto reset_views = [&] {
        if (game) {
            jet.reset(game->view(world));
        } else {
            player.reset(testbed::player_view(world));
        }
    };
    reset_views();
    bool quit = false;

    sim::Console console{world};
    console.add_command("pause", "pause the sim clock", [&](auto, sim::Console::Output& out) {
        clock.set_paused(true);
        out.emplace_back("paused");
    });
    console.add_command("resume", "resume the sim clock", [&](auto, sim::Console::Output& out) {
        clock.set_paused(false);
        out.emplace_back("running");
    });
    console.add_command(
        "timescale", "timescale X: sim seconds per wall second",
        [&](std::span<const std::string_view> args, sim::Console::Output& out) {
            double x = 0.0;
            if (args.size() != 1 || !sim::parse_double(args[0], x) || x < 0.0 || x > 64.0) {
                out.emplace_back("usage: timescale X (0 to 64)");
                return;
            }
            clock.set_time_scale(x);
            out.push_back(std::format("time scale {}", x));
        });
    console.add_command("save", "save FILE: write a snapshot now",
                        [&](std::span<const std::string_view> args, sim::Console::Output& out) {
                            if (args.size() != 1) {
                                out.emplace_back("usage: save FILE");
                                return;
                            }
                            const std::string path{args[0]};
                            out.push_back(sim::save_snapshot_file(world, path)
                                              ? std::format("saved {} at tick {}, hash {:016x}",
                                                            path, world.tick(), world.state_hash())
                                              : std::format("cannot write {}", path));
                        });
    console.add_command("load", "load FILE: replace the world with a snapshot",
                        [&](std::span<const std::string_view> args, sim::Console::Output& out) {
                            if (args.size() != 1) {
                                out.emplace_back("usage: load FILE");
                                return;
                            }
                            if (recorder) {
                                out.emplace_back("cannot load while recording");
                                return;
                            }
                            const std::string path{args[0]};
                            const sim::LoadResult r = sim::load_snapshot_file(world, path);
                            if (!r.ok) {
                                out.push_back(std::format("cannot load {}: {}", path, r.error));
                                return;
                            }
                            reset_views();
                            if (emitter) {
                                emitter->resend_all();  // the snapshot has its own controls
                            }
                            out.push_back(std::format("loaded {} at tick {}, hash {:016x}", path,
                                                      world.tick(), world.state_hash()));
                        });
    console.add_command("fullscreen", "toggle borderless fullscreen",
                        [&](auto, sim::Console::Output&) { window.toggle_fullscreen(); });
    console.add_command("bindings", "open or close the binding screen",
                        [&](auto, sim::Console::Output& out) {
                            if (binding_screen) {
                                binding_screen->toggle();
                            } else {
                                out.emplace_back("no bindings in the testbed world");
                            }
                        });
    console.add_command("quit", "quit", [&](auto, sim::Console::Output&) { quit = true; });

    render::DebugUi ui{console, session.ring()};
    platform::RunProfiler profiler{5.0};
    OverlayStats stats;
    LatencyStats latency;
    double throttle = 0.0;  // the testbed player starts at idle
    std::size_t next_test_step = 0;
    const double start_s = platform::seconds_since_start();
    std::uint64_t frames = 0;

    const auto submit = [&](sim::CommandType type, double value) {
        (void)world.submit({.tick = world.tick(), .type = type, .target = 0, .value = value});
    };

    // Read the controls for the next tick and queue their commands. Returns
    // the SDL timestamp of the oldest input event behind them (0 if none).
    std::vector<sim::Command> commands;
    std::vector<std::size_t> local_actions;  // UI actions for the main thread
    const auto sample_input = [&](double dt) -> std::uint64_t {
        if (devices->generation() != attached_generation) {
            attached_generation = devices->generation();
            const auto connected = devices->connected();
            mapper->attach(connected);
        }
        mapper->update(dt, devices->keyboard(), frame);
        for (const input::ActionEdge& e : frame.edges) {
            if (!e.pressed) {
                continue;
            }
            switch (e.action) {
                case flight::action::kPause:
                    clock.set_paused(!clock.paused());
                    VIPER_LOG_INFO("app", "{}", clock.paused() ? "paused" : "running");
                    break;
                case flight::action::kConsole:
                case flight::action::kBindingScreen: local_actions.push_back(e.action); break;
                default: break;
            }
        }
        commands.clear();
        emitter->emit(frame, world.tick(), commands);
        for (const sim::Command& c : commands) {
            (void)world.submit(c);
        }
        const std::uint64_t oldest = devices->take_oldest_event_ns();
        return commands.empty() ? 0 : oldest;
    };

    // Sim thread body: read the joysticks, then run the ticks owed, each
    // with the controls read right before it.
    sim_body = [&](const platform::SimThread::Wake& w) {
        profiler.record_dropped(w.dropped);
        if (devices) {
            SDL_UpdateJoysticks();
            std::array<SDL_Event, 64> joystick_events{};
            int n = 0;
            while ((n = SDL_PeepEvents(joystick_events.data(),
                                       static_cast<int>(joystick_events.size()), SDL_GETEVENT,
                                       kFirstJoystickEvent, kLastJoystickEvent)) > 0) {
                for (int i = 0; i < n; ++i) {
                    devices->handle_event(joystick_events[static_cast<std::size_t>(i)], false);
                }
            }
        }
        for (std::uint32_t i = 0; i < w.ticks; ++i) {
            if (game) {
                if (const std::uint64_t oldest = sample_input(sim::kTickSeconds); oldest != 0) {
                    const std::uint64_t now = SDL_GetTicksNS();
                    latency.add(now > oldest ? static_cast<double>(now - oldest) * 1e-6 : 0.0);
                }
            }
            const std::uint64_t t0 = platform::monotonic_ns();
            world.step();
            const std::uint64_t dt = platform::monotonic_ns() - t0;
            profiler.record_tick(dt);
            stats.tick(static_cast<double>(dt) * 1e-6);
            if (game) {
                jet.publish(game->view(world));
            } else {
                player.publish(testbed::player_view(world));
            }
        }
        if (game && w.ticks == 0) {
            // No tick owed (paused, or a poll-only wake): still read the
            // controls, so pause and the binding screen work; commands queue
            // for the next tick.
            (void)sample_input(0.0);
        }
    };

    // Main-thread events: everything but the joysticks, which the sim
    // thread takes (testbed: no joysticks are opened, so take everything).
    const auto next_event = [&](SDL_Event& ev) {
        if (!devices) {
            return SDL_PollEvent(&ev);
        }
        return SDL_PeepEvents(&ev, 1, SDL_GETEVENT, SDL_EVENT_FIRST, kFirstJoystickEvent - 1) > 0 ||
               SDL_PeepEvents(&ev, 1, SDL_GETEVENT, kLastJoystickEvent + 1, SDL_EVENT_LAST) > 0;
    };

    sim_thread.start();
    while (!quit) {
        VIPER_PROFILE_FRAME();
        const std::uint64_t frame_start = platform::monotonic_ns();

        SDL_PumpEvents();
        std::unique_lock lock{sim_thread.mutex()};
        SDL_Event ev;
        while (next_event(ev)) {
            if (ev.type == SDL_EVENT_KEY_DOWN && !ev.key.repeat &&
                (ev.key.key == SDLK_GRAVE || ev.key.key == SDLK_F1)) {
                ui.toggle_console();
                continue;
            }
            if (ev.type == SDL_EVENT_TEXT_INPUT && std::string_view{ev.text.text} == "`") {
                continue;  // the console toggle, not text
            }
            const bool ui_wants = renderer->handle_event(ev);
            if (devices) {
                // Keys go to the UI while it has keyboard focus; joysticks always reach the jet.
                devices->handle_event(ev, ui_wants || ui.console_open());
            }
            switch (ev.type) {
                case SDL_EVENT_QUIT:
                case SDL_EVENT_WINDOW_CLOSE_REQUESTED: quit = true; break;
                case SDL_EVENT_WINDOW_PIXEL_SIZE_CHANGED:
                case SDL_EVENT_WINDOW_RESTORED:
                case SDL_EVENT_WINDOW_ENTER_FULLSCREEN:
                case SDL_EVENT_WINDOW_LEAVE_FULLSCREEN: renderer->request_resize(); break;
                case SDL_EVENT_KEY_DOWN: {
                    const bool alt = (ev.key.mod & SDL_KMOD_ALT) != 0;
                    if (ev.key.key == SDLK_F11 || (alt && ev.key.key == SDLK_RETURN)) {
                        if (!ev.key.repeat) {
                            window.toggle_fullscreen();
                        }
                    } else if (ui_wants || game) {
                        break;  // the flight world's keys come from the bindings
                    } else if (ev.key.key == SDLK_PAUSE && !ev.key.repeat) {
                        clock.set_paused(!clock.paused());
                        VIPER_LOG_INFO("app", "{}", clock.paused() ? "paused" : "running");
                    } else if (ev.key.key == SDLK_PAGEUP || ev.key.key == SDLK_PAGEDOWN) {
                        throttle = std::clamp(throttle + (ev.key.key == SDLK_PAGEUP ? 0.1 : -0.1),
                                              0.0, 1.0);
                        submit(testbed::command::kThrottle, throttle);
                    } else if (!ev.key.repeat &&
                               (ev.key.key == SDLK_UP || ev.key.key == SDLK_DOWN)) {
                        submit(testbed::command::kPitch, ev.key.key == SDLK_UP ? -1.0 : 1.0);
                    } else if (!ev.key.repeat &&
                               (ev.key.key == SDLK_LEFT || ev.key.key == SDLK_RIGHT)) {
                        submit(testbed::command::kRoll, ev.key.key == SDLK_LEFT ? -1.0 : 1.0);
                    }
                    break;
                }
                case SDL_EVENT_KEY_UP:
                    if (game) {
                        break;
                    }
                    if (ev.key.key == SDLK_UP || ev.key.key == SDLK_DOWN) {
                        submit(testbed::command::kPitch, 0.0);
                    } else if (ev.key.key == SDLK_LEFT || ev.key.key == SDLK_RIGHT) {
                        submit(testbed::command::kRoll, 0.0);
                    }
                    break;
                default: break;
            }
        }

        if (devices) {
            for (const std::size_t action : local_actions) {
                if (action == flight::action::kConsole) {
                    ui.toggle_console();
                } else if (action == flight::action::kBindingScreen) {
                    binding_screen->toggle();
                }
            }
            local_actions.clear();
        }
        const double now_s = platform::seconds_since_start();
        if (o.self_test && next_test_step < std::size(kSelfTest) &&
            now_s - start_s >= kSelfTest[next_test_step].first) {
            const TestStep step = kSelfTest[next_test_step++].second;
            VIPER_LOG_INFO("selftest", "step {}", static_cast<int>(step));
            switch (step) {
                case TestStep::FullscreenOn:
                case TestStep::FullscreenOff: window.toggle_fullscreen(); break;
                case TestStep::Resize1: SDL_SetWindowSize(window.sdl(), 1280, 720); break;
                case TestStep::Resize2: SDL_SetWindowSize(window.sdl(), 960, 600); break;
                case TestStep::Console:
                    ui.toggle_console();
                    (void)console.execute(game ? "set flight.pitch_trim_rate 0.6"
                                               : "set testbed.climb_gain 0.03");
                    break;
                case TestStep::Bindings:
                    if (binding_screen) {
                        binding_screen->toggle();
                    }
                    break;
                case TestStep::Quit: quit = true; break;
            }
        }
        if (o.seconds && now_s - start_s >= *o.seconds) {
            quit = true;
        }

        lock.unlock();

        // Render: interpolate between the last two ticks. The lock is held
        // while the overlay and the debug UI are built, not across the present.
        if (renderer->begin_frame()) {
            lock.lock();
            const double alpha = sim_thread.alpha(platform::monotonic_ns());
            std::vector<std::pair<std::string, std::string>> overlay{
                {"sim",
                 std::format("tick {}  t {:.2f} s{}", world.tick(), sim::seconds(world.tick()),
                             clock.paused()              ? "  PAUSED"
                             : clock.time_scale() != 1.0 ? std::format("  x{}", clock.time_scale())
                                                         : std::string{})},
                {"tick rate", std::format("{:.1f} /s", stats.ticks_per_s)},
                {"tick", std::format("{:.3f} ms (peak {:.3f})", stats.tick_ms, stats.tick_ms_peak)},
                {"frame", std::format("{:.2f} ms (peak {:.2f}), {:.0f} fps", stats.frame_ms,
                                      stats.frame_ms_peak, stats.fps)},
            };
            if (game) {
                const flight::JetView v = jet.interpolated(alpha);
                const auto& d = v.data;
                constexpr double kDeg = 57.29577951308232;
                overlay.emplace_back("flight",
                                     std::format("{:.0f} ft, {:.0f} KCAS, M{:.2f}, {:+.0f} ft/min",
                                                 sim::to_feet(sim::Length{d.altitude}),
                                                 sim::to_knots(sim::Speed{d.cas}), d.mach,
                                                 d.vertical_speed * 196.850394));
                overlay.emplace_back("attitude",
                                     std::format("hdg {:03.0f}, pitch {:+.1f}, bank {:+.1f}",
                                                 std::fmod(d.heading * kDeg + 360.0, 360.0),
                                                 d.pitch * kDeg, d.roll * kDeg));
                overlay.emplace_back("aero",
                                     std::format("AoA {:.1f}, {:.2f} g{}", d.alpha_deg, d.nz,
                                                 d.weight_on_wheels ? ", on wheels" : ""));
                overlay.emplace_back(
                    "engine", std::format("throttle {:.0f}%, power {:.0f}%{}, fuel {:.0f} kg",
                                          v.axes[flight::axis::kThrottle] * 100.0, v.power,
                                          v.power > 50.0 ? " AB" : "", d.fuel));
                overlay.emplace_back(
                    "config", std::format("gear {}, speed brake {}, NWS {}",
                                          v.gear >= 1.0   ? "down"
                                          : v.gear <= 0.0 ? "up"
                                                          : "moving",
                                          v.speed_brake ? "out" : "in", v.nws ? "on" : "off"));
                overlay.emplace_back("stick",
                                     std::format("pitch {} roll {} yaw {}  brakes {} {}",
                                                 axis_text(v.axes[flight::axis::kPitch]),
                                                 axis_text(v.axes[flight::axis::kRoll]),
                                                 axis_text(v.axes[flight::axis::kYaw]),
                                                 axis_text(v.axes[flight::axis::kBrakeLeft]),
                                                 axis_text(v.axes[flight::axis::kBrakeRight])));
                overlay.emplace_back(
                    "trim", std::format("pitch {:+.2f} g, roll {:+.1f} deg/s, yaw {:+.1f} deg",
                                        v.pitch_trim, v.roll_trim, v.yaw_trim));
                overlay.emplace_back(
                    "input",
                    std::format("{} device(s); latency {:.2f} ms mean, {:.2f} max (5 s)",
                                devices->devices().size(), latency.mean_shown, latency.max_shown));
                overlay.emplace_back(
                    "sim thread",
                    std::format("wakes late {:.3f} ms mean, {:.3f} max (5 s)",
                                latency.wake_late_mean_shown, latency.wake_late_max_shown));
            } else {
                const testbed::PlayerView pv = player.interpolated(alpha);
                const sim::geo::Geodetic g = sim::geo::to_geodetic(pv.ecef);
                overlay.emplace_back("entities", std::format("{}", world.ecs().alive_count()));
                overlay.emplace_back(
                    "player", std::format("{:.0f} ft, {:.0f} kt, engine {:.0f}%, fuel {:.0f} kg",
                                          sim::to_feet(g.height),
                                          sim::to_knots(sim::Speed{sim::norm(pv.velocity)}),
                                          pv.engine * 100.0, pv.fuel_kg));
                overlay.emplace_back("throttle", std::format("{:.0f}%", throttle * 100.0));
            }
            overlay.emplace_back(
                "gpu", std::format("{} ({}x{}, {})", device.device_name(), renderer->width(),
                                   renderer->height(), window.video_driver()));
            overlay.emplace_back(
                "validation",
                std::format("{} warnings, {} errors", platform::VulkanDevice::validation_warnings(),
                            platform::VulkanDevice::validation_errors()));
            ui.draw(overlay);
            if (binding_screen) {
                binding_screen->draw(frame);
            }
            lock.unlock();
            renderer->end_frame({0.05F, 0.09F, 0.16F, 1.0F});
            ++frames;
        } else {
            platform::sleep_for_ns(5'000'000);  // minimised: don't spin
        }

        const std::uint64_t frame_ns = platform::monotonic_ns() - frame_start;
        lock.lock();
        profiler.record_frame(frame_ns);
        stats.frame(static_cast<double>(frame_ns) * 1e-6);
        stats.update(now_s);
        latency.update(now_s, sim_thread);
        (void)profiler.maybe_report(platform::seconds_since_start());
    }
    sim_thread.stop();
    profiler.report_now(platform::seconds_since_start());

    if (recorder) {
        const sim::Recording rec = recorder->finish();
        if (sim::save_recording_file(rec, o.record)) {
            VIPER_LOG_INFO("app", "recorded {} commands to {}{}", rec.commands.size(), o.record,
                           game ? " (replay: viper_headless --world flight --replay FILE)" : "");
        } else {
            VIPER_LOG_ERROR("app", "cannot write {}", o.record);
        }
    }

    const std::uint64_t warnings = platform::VulkanDevice::validation_warnings();
    const std::uint64_t errors = platform::VulkanDevice::validation_errors();
    VIPER_LOG_INFO("app",
                   "quit: {} frames, tick {}, {} swapchain rebuilds, validation {} "
                   "warnings / {} errors, final hash {:016x}",
                   frames, world.tick(), renderer->swapchain_rebuilds(), warnings, errors,
                   world.state_hash());
    binding_screen.reset();
    renderer.reset();
    if (o.self_test && (errors > 0 || warnings > 0 || frames == 0)) {
        VIPER_LOG_ERROR("selftest", "FAILED: {} frames, {} validation warnings, {} errors", frames,
                        warnings, errors);
        return 3;
    }
    if (o.self_test) {
        VIPER_LOG_INFO("selftest", "passed");
    }
    return 0;
}
