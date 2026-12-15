// viper: the windowed app (M2: the testbed world, a clear colour, the debug UI).
//
//   viper [options]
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
// Keys: ` or F1 console, F11 or Alt+Enter fullscreen, Page Up/Down throttle,
// arrows pitch and roll, Pause pause. Console: help, set/get/reset tunables,
// save FILE, load FILE, pause, resume, timescale X, fullscreen, quit.
#include <viper/core/log.hpp>
#include <viper/core/profile.hpp>
#include <viper/platform/platform.hpp>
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
#include <charconv>
#include <cstdio>
#include <format>
#include <memory>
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
using viper::core::LogLevel;

struct Options {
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
        if (a == "--entities") {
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

// Steps of --self-test: (wall seconds, action). Covers the M2 acceptance
// checks that need a window: fullscreen both ways, resizes, the console.
enum class TestStep { FullscreenOn, FullscreenOff, Resize1, Resize2, Console, Quit };

constexpr std::pair<double, TestStep> kSelfTest[] = {
    {1.0, TestStep::FullscreenOn}, {2.0, TestStep::FullscreenOff}, {2.6, TestStep::Resize1},
    {3.2, TestStep::Resize2},      {3.8, TestStep::Console},       {4.6, TestStep::Quit},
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
    if (o.load.empty()) {
        testbed::setup(world, {.entities = o.entities});
    } else {
        testbed::register_types(world);
        const sim::LoadResult r = sim::load_snapshot_file(world, o.load);
        if (!r.ok) {
            VIPER_LOG_ERROR("app", "cannot load {}: {}", o.load, r.error);
            return 1;
        }
    }
    VIPER_LOG_INFO("app", "world: seed {}, tick {}, {} entities", world.seed(), world.tick(),
                   world.ecs().alive_count());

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

    std::unique_ptr<sim::Recorder> recorder;
    if (!o.record.empty()) {
        recorder = std::make_unique<sim::Recorder>(world, platform::platform_tag());
    }

    platform::FixedStepClock clock;
    sim::PresentationBuffer<testbed::PlayerView> player;
    player.reset(testbed::player_view(world));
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
                            player.reset(testbed::player_view(world));
                            out.push_back(std::format("loaded {} at tick {}, hash {:016x}", path,
                                                      world.tick(), world.state_hash()));
                        });
    console.add_command("fullscreen", "toggle borderless fullscreen",
                        [&](auto, sim::Console::Output&) { window.toggle_fullscreen(); });
    console.add_command("quit", "quit", [&](auto, sim::Console::Output&) { quit = true; });

    render::DebugUi ui{console, session.ring()};
    platform::RunProfiler profiler{5.0};
    OverlayStats stats;
    double throttle = 0.0;  // the testbed player starts at idle
    std::size_t next_test_step = 0;
    const double start_s = platform::seconds_since_start();
    std::uint64_t last_ns = platform::monotonic_ns();
    std::uint64_t frames = 0;

    const auto submit = [&](sim::CommandType type, double value) {
        (void)world.submit({.tick = world.tick(), .type = type, .target = 0, .value = value});
    };

    while (!quit) {
        VIPER_PROFILE_FRAME();
        const std::uint64_t frame_start = platform::monotonic_ns();

        SDL_Event ev;
        while (SDL_PollEvent(&ev)) {
            if (ev.type == SDL_EVENT_KEY_DOWN && !ev.key.repeat &&
                (ev.key.key == SDLK_GRAVE || ev.key.key == SDLK_F1)) {
                ui.toggle_console();
                continue;
            }
            if (ev.type == SDL_EVENT_TEXT_INPUT && std::string_view{ev.text.text} == "`") {
                continue;  // the console toggle, not text
            }
            const bool ui_wants = renderer->handle_event(ev);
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
                    } else if (ui_wants) {
                        break;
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
                    if (ev.key.key == SDLK_UP || ev.key.key == SDLK_DOWN) {
                        submit(testbed::command::kPitch, 0.0);
                    } else if (ev.key.key == SDLK_LEFT || ev.key.key == SDLK_RIGHT) {
                        submit(testbed::command::kRoll, 0.0);
                    }
                    break;
                default: break;
            }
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
                    (void)console.execute("set testbed.climb_gain 0.03");
                    break;
                case TestStep::Quit: quit = true; break;
            }
        }
        if (o.seconds && now_s - start_s >= *o.seconds) {
            quit = true;
        }

        // Fixed-step sim: run the ticks owed, publish presentation state.
        const std::uint64_t now_ns = platform::monotonic_ns();
        const auto adv = clock.advance(now_ns - last_ns);
        last_ns = now_ns;
        profiler.record_dropped(adv.dropped);
        for (std::uint32_t i = 0; i < adv.ticks; ++i) {
            const std::uint64_t t0 = platform::monotonic_ns();
            world.step();
            const std::uint64_t dt = platform::monotonic_ns() - t0;
            profiler.record_tick(dt);
            stats.tick(static_cast<double>(dt) * 1e-6);
            player.publish(testbed::player_view(world));
        }

        // Render: interpolate between the last two ticks.
        if (renderer->begin_frame()) {
            const testbed::PlayerView pv = player.interpolated(adv.alpha);
            const sim::geo::Geodetic g = sim::geo::to_geodetic(pv.ecef);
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
                {"entities", std::format("{}", world.ecs().alive_count())},
                {"player", std::format("{:.0f} ft, {:.0f} kt, engine {:.0f}%, fuel {:.0f} kg",
                                       sim::to_feet(g.height),
                                       sim::to_knots(sim::Speed{sim::norm(pv.velocity)}),
                                       pv.engine * 100.0, pv.fuel_kg)},
                {"throttle", std::format("{:.0f}%", throttle * 100.0)},
                {"gpu", std::format("{} ({}x{}, {})", device.device_name(), renderer->width(),
                                    renderer->height(), window.video_driver())},
                {"validation", std::format("{} warnings, {} errors",
                                           platform::VulkanDevice::validation_warnings(),
                                           platform::VulkanDevice::validation_errors())},
            };
            ui.draw(overlay);
            renderer->end_frame({0.05F, 0.09F, 0.16F, 1.0F});
            ++frames;
        } else {
            platform::sleep_for_ns(5'000'000);  // minimised: don't spin
        }

        const std::uint64_t frame_ns = platform::monotonic_ns() - frame_start;
        profiler.record_frame(frame_ns);
        stats.frame(static_cast<double>(frame_ns) * 1e-6);
        stats.update(now_s);
        (void)profiler.maybe_report(platform::seconds_since_start());
    }
    profiler.report_now(platform::seconds_since_start());

    if (recorder) {
        const sim::Recording rec = recorder->finish();
        if (sim::save_recording_file(rec, o.record)) {
            VIPER_LOG_INFO("app", "recorded {} commands to {}", rec.commands.size(), o.record);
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
