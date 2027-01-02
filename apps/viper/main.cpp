// viper: the windowed app. The F-16 flight world flown with a HOTAS or the
// keyboard (M6), drawn from the cockpit with the HUD over the baked theatre's
// terrain and a physically based sky (M5). --testbed runs the M2 world.
//
// Without options it begins in the main menu (menu.hpp). A flight begins with a
// state loaded into the world that is there (flights.hpp), behind a cover until
// the terrain around it has loaded. While a menu is open the sim stands still and
// no control reaches the jet.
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
//     --record FILE        record the flight; written when it ends. The next flight of the same
//                          run goes to FILE with -2 before the extension, and so on
//     --acmi FILE          write the flight as a Tacview ACMI file (10 samples/s), and the next
//                          ones as with --record
//     --video-driver NAME  wayland, x11 or windows (default: SDL's choice)
//     --validation         enable Vulkan validation layers (warnings go to the log)
//     --fullscreen         start in borderless fullscreen
//     --no-vsync           mailbox/immediate present instead of FIFO
//     --seconds S          quit after S wall seconds
//     --spike-ms F         log a warning line for every frame whose GPU span exceeds F ms:
//                          per-pass times and terrain/stress counters (default 0: off)
//     --paused             start with the sim clock paused (repeatable screenshots)
//     --self-test          toggle fullscreen, resize, use the console, begin the
//                          flight again, then quit;
//                          exit code 3 if any validation message was seen,
//                          5 if the renderer stopped (a pipeline could not be built),
//                          6 if an audio device opened but never played,
//                          9 if the flight did not begin again
//     --log-dir DIR, --log-level LEVEL   as viper_headless
//   Rendering (M5):
//     --theatre DIR        baked theatre (default: $VIPER_THEATRE, else
//                          <cache dir>/out/nevada if baked, else data/terrain/nellis-test)
//     --no-terrain         no terrain: flat ground for the jet, sky only
//     --utc YYYY-MM-DDTHH:MM   sim date and time at tick 0, UTC: the sun and the sensors
//                          (default 2026-10-15T18:30; --date is the same)
//     --air LAT,LON,FT,HDG,KT  start in the air (trimmed, gear up) instead of the runway
//     --wind FROM,KT           steady wind: true direction it blows from, knots
//     --loadout S1,...,S9      external stores on stations 1 to 9: - (nothing),
//                              kestrel, merlin (stations 1-3 and 7-9), tank370
//                              (stations 4 and 6, full); e.g.
//                              merlin,kestrel,-,tank370,-,tank370,-,kestrel,merlin
//     --view LAT,LON,FT,HDG,PITCH[,ROLL]  free camera at a fixed place (no cockpit)
//     --fov DEG            vertical field of view (default 70)
//     --look YAW,PITCH     cockpit: start with the head turned (deg, right and up +)
//     --mirror             a rear-view mirror window (a second view; console:
//                          render mirror on|off); with --screenshot also
//                          writes FILE's name with -mirror added
//     --no-mirror          VR only: do not acquire a window image (the eyes
//                          then wait on nothing outside themselves)
//     --exposure EV100     fixed exposure value (default: automatic exposure)
//     --debug-view NAME    depth, velocity or luminance in false colour, or photos: the
//                          terrain tinted by its imagery's metres per pixel (0.6 blue,
//                          1.2 green, 2.4 yellow, 4.8 orange, coarser red; darker where a
//                          smaller mip is read), or rays or waiting: what the rays of the
//                          weather's clouds do and what that costs the GPU, counts in the log
//                          (engine/render/README.md), or lines or triangle-size: the meshes'
//                          triangles (red: a pixel or less, green: 128 and more) (default: final)
//     --clouds-look B,S,R  how bright the weather's clouds are (1: as worked out), how much of
//                          their shade is lifted, 0..1, and how much their small bumps show
//                          (default 1.1,0.3,0.5; F5)
//     --count-triangles    the GPU counts the triangles and shaded pixels of the ground, the city
//                          and so on: in F3, F5, the log and the rows of --views (console:
//                          render count-triangles on|off; F5)
//     --render-scale X     scene resolution / window resolution, 0.25..2 (default 1)
//     --msaa N             anti-aliasing samples per pixel: 1 (off), 2, 4, 8 (default 4)
//     --terrain-slots N    resident terrain nodes (default 2048, ~300 KB each with BC7)
//     --terrain-lod-pixels F  pixels a terrain mesh cell may span, 1..16 (default 3, in
//                          the headset 4; console: render terrain-lod-pixels F)
//     --terrain-mesh fixed|adaptive|fine  the same grid for every terrain node, coarser
//                          where the ground is flat (the default), or also finer on the
//                          nearest ridges (more triangles there); console: render
//                          terrain-mesh
//     --terrain-mesh-pixels F  pixels of height error a coarser grid may have, 0.25..8
//                          (default 1; console: render terrain-mesh-pixels F)
//     --terrain-sharp-photos on|off  each terrain node carries the next finer level's
//                          photos too: they reach twice as far with the same mesh, for more
//                          GPU memory (default: on in the headset, else off)
//     --terrain-materials FILE  detail materials (tools/materials/build.py; default
//                          <cache dir>/materials/terrain.vmt if built; "none": off)
//     --opentrack [PORT]   head tracking from OpenTrack's UDP output (default 4242)
//     --vr                 VR through OpenXR (SteamVR, Monado): the headset shows the
//                          cockpit, the window mirrors the left eye; keypad 5 recentres
//     --no-eye-mask        VR only: also shade what the headset's lenses never show (to
//                          compare; by default the runtime's hidden-area mask is drawn first)
//     --vr-sharp F         how far from the middle of the view to its edge, by angle, all is as
//     fine as
//                          it can be, 0.3..1; beyond that the GPU shades blocks of pixels at once,
//                          which is quicker (default 1: nowhere; console: render vr-sharp F; F5)
//     --fly                fly at once, from the runway, without the main menu. So do --air,
//                          --load, --fight, --record, --acmi, --vr, --paused, and everything
//                          that is a camera, a viewer or a run with nobody there
//     --route FILE         load a route (viper/mission/route.hpp) into the jet, for every flight
//                          of the menu, or with --fly for the one that begins at once. If it
//                          names take-off time, wind and stores, they hold too; options
//                          behind it change them
//     --menu               begin in the main menu, also with --record, --acmi, --paused,
//                          --screenshot or --self-test (which then goes through the menus)
//     --cockpit FILE       a cockpit model (.glb) in place of the code placeholder:
//                          the head starts at its pt_eye_design (default
//                          <cache dir>/models/f16c_cockpit.glb if tools/art/import_f16.py
//                          made it; "none": the placeholder)
//     --place-model FILE   draw a glTF model (.glb/.gltf) 25 m ahead of the first
//                          view, seen from its front left (model loader check)
//   Stress scene (visual-fidelity slice; tools/stress/README.md):
//     --stress ID          draw a city and forest stress scene: "generated" (a tiny one made
//                          in code, no data needed) or <cache dir>/stress/ID.vscene as
//                          tools/stress/extract_osm.py wrote it. Off by default; with it off
//                          nothing changes. Exit 2 if the scene cannot be read, 5 if the
//                          GPU cannot draw it (it needs multiDrawIndirect for the
//                          buildings)
//     --stress-tree-distance M  trees beyond M metres are culled and shrink away over the
//                          last fifth of it (default 5000; 0: no limit, the worst case)
//     --stress-min-pixels P  buildings and roads smaller than P pixels on screen are
//                          not drawn (0..50, default 0.5; 0: draw all)
//     --stress-tree-far-pixels P  trees shorter than P pixels on screen are drawn with a
//                          simpler shape (0..200, default 8; 0: none; console: render
//                          stress-tree-far-pixels P)
//     --stress-verify      compare the GPU cull's counts with a CPU cull every frame; exit 8
//                          if they differ (or were never compared)
//     --stress-shadows     sun shadows of the buildings on the terrain and on each other
//                          (needs --stress; off by default, then nothing changes; faded out
//                          between 5 and 3 degrees of sun; console: render stress-shadows)
//     --stress-shadow-trees  the trees cast too, out to about 1.8 km
//     --stress-shadow-freeze  draw the shadow maps once, then keep them
//     --stress-shadow-strength F  how dark on the photo terrain, 0..1 (default 0.75; on
//                          objects always 1)
//     --stress-shadow-far-texels T  beyond about 3.6 km only buildings whose shadow is at
//                          least T map texels (8 m each) long cast one, 1..8 (default 1;
//                          more is cheaper, but distant suburbs get brighter; console:
//                          render stress-shadow-far-texels)
//     --no-stress-shadow-view-cull  beyond about 1.8 km draw the shadows of low buildings
//                          behind you too (to compare; console: render stress-shadow-view-cull)
//     --stress-shadow-size N  texels of a map's side: 1024, 2048 (default) or 4096
//     --stress-shadow-levels N  map levels, 1..6 (default 6: out to about 7 km)
//   Clouds (visual-fidelity slice):
//     --clouds             clouds over the whole scene: the weather of the theatre, as --weather 1.
//                          Off by default; with them off nothing changes. Exit 5 if the GPU cannot
//                          take them.
//     --weather SEED       the weather of the theatre (world/weather.hpp) at the time of the
//                          flight: it is not the same everywhere, and goes on. Another number is
//                          another history of highs, lows and fronts
//     --weather-climate N  that of data/climate/N.csv, wherever one flies (default: the one of the
//                          airfield closest by)
//     --weather-lively F   how much weather there is in it, 0.25..3 (default 1: as the climate is,
//                          data/climate)
//     --clouds-weather W   weather (as --clouds), or around: without a weather model, for tests: a
//                          front from one side, that has come closing=0..1. Then numbers to
//                          change, with commas, as in around,closing=0.8,seed=3. All of them:
//                          Weather in render/clouds_weather.hpp. Console, while flying: render
//                          sky W
//     --clouds-quality Q   reference (the best there is, up to about 4 ms in a headset), high,
//                          target (default, the one to fly with) or low (for the heaviest city
//                          view): resolution and how often a ray looks at most
//     --clouds-keep F      share of far clouds kept from the last frames, 0..0.98, against shimmer
//     --no-clouds-far-view  march far clouds for each eye and in every frame, dearer (to compare;
//                          console: render cloud-far-view on|off; F5)
//     --clouds-scale F     march resolution relative to the scene target (0.25..1; default the
//                          quality's); in a headset by angle: as fine as that scale on a 1080p
//                          screen
//     --clouds-steps N     how often a ray looks at most on its way (4..1024; default the
//                          quality's). With fewer it takes longer steps to the same end
//                          Console, while flying: render clouds on|off, cloud-quality,
//                          cloud-scale, cloud-steps
//   Effects:
//     --fires              fires in the desert all around Las Vegas; their smoke leans with the
//                          wind (--wind). Off by default. Console: render fires on|off
//     --fire LAT,LON,WIDTH,SOOT  one more: metres across, and from 0 (pale smoke, as of brush)
//                          to 1 (black, as of fuel)
//   Fight (crude-fight slice):
//     --fight              an AI bandit ahead; starts in the air north of Nellis
//                          unless --air is given
//     --bandit NM,FT,BEHAVIOUR  bandit range ahead, altitude and behaviour
//                          (straight, weave or fight; default 25,20000,fight)
//     --wingman [N]        1 to 3 AI pilots beside you, with the same jet and stores, in every
//                          flight. They take off and land after you and follow you in a wedge: 2 on
//                          the left, 3 on the right, 4 follows 3. Without you they fly the route.
//                          What they say stands at the top of the window
//     --bandit-model FILE  draw bandits and wingmen with this glTF model (default
//                          <cache dir>/models/f16c.glb if built; "none": not drawn)
//     --model FILE         view a glTF model (.glb/.gltf): it hangs in the sky and the
//                          camera orbits it (testbed world, no terrain unless --theatre
//                          is given). Mouse: right drag orbits, wheel zooms. Keys: Tab and
//                          Shift+Tab pick a hinge_ or slide_ part, Left/Right (or - and =)
//                          move it (Shift: 10 steps; a step is 1 deg or 1 cm), 0 zeroes
//                          all parts, Home resets the camera, F3 shows the part and the
//                          model's numbers, F12 or --screenshot takes a picture
//   Benchmark (tests/bench/README.md; tools/local/check.sh bench):
//     --bench N            settle the terrain, warm up, sample N frames of raw per-pass GPU
//                          times, append one JSON row to --bench-out, quit. Implies --paused,
//                          --no-vsync and a fixed exposure (EV100 14 unless --exposure).
//                          Exit 7 if the terrain never settled or the run stopped early
//                          (no row written), 3 if validation saw a message
//     --bench-cameras FILE, --bench-camera NAME   the camera: a line of FILE, used as --air
//     --bench-sweep FROM TO  instead of --bench-camera: two lines of FILE. A free camera (no
//                          cockpit, level) holds FROM until sampling, then flies linearly to
//                          TO over the sampled frames; the sim stays paused
//     --bench-series FILE  also write one JSON line per sampled frame to FILE
//     --bench-out FILE     where the row is appended
//     --bench-commit TEXT, --bench-theatre TEXT   identity stated in the row
//     --bench-hz HZ        with --vr: the headset refresh rate this run is labelled with
//                          (set it in the runtime; the row also states the runtime's period)
//   Sound (plan B; flight world):
//     --no-sound           no audio device, no sound
//     --audio-device NAME  play on the device whose name contains NAME (default:
//                          the system default; the log lists the devices if none match)
//     --volume DB          master volume in dB (default 0)
//     --sound-tuning FILE  cockpit sound tuning (default: <config dir>/cockpit_sound.txt,
//                          written by the F4 panel's Save)
//     --sound-bench        open the sound panel with the bench on: sliders drive
//                          the cockpit sound instead of the jet
//   Pictures. Every one has the view, time and sky it was taken of in the file:
//     --screenshot FILE    write a PNG once the terrain has loaded (or after
//                          --screenshot-after S, default 4 s, at the latest
//                          three times that), then quit
//     --like PICTURE       the view (as --view), time, sky and exposure of a picture that F12,
//                          --screenshot or --views took; options behind it change them
//     --views FILE         pictures and GPU times of many views in one run
//     (tests/render/README.md).
//                          Each line of FILE is a name and what is different from this command
//                          line, of --view, --like, --fov, --look, --utc, --exposure, --debug-view,
//                          --msaa,
//                          --render-scale, --terrain-lod-pixels, --terrain-mesh,
//                          --terrain-mesh-pixels and all --clouds options. Writes NAME.png and a
//                          row of GPU times (as --bench) to --views-out, then quits. Implies
//                          --paused and --no-vsync. Exit 7 if the terrain of a view never settled
//     --views-out DIR      where to; its rows.jsonl is begun anew
//     --views-only TEXT    only views whose names contain TEXT (or one of several, with commas)
//     --size WxH           size of the window, pixels (default 1600x900)
//     --two-eyes           both eyes of a headset without one, 3560 x 3560 each, the left one
//     shown:
//                          pictures and GPU times as in VR (all but its hidden-area mask)
//
// Keys: ` or F1 console, F11 or Alt+Enter fullscreen, F3 overlay, F4 sound panel, F5
// performance panel, F6 seat panel (where the pilot sits, how large the world feels in the
// headset; kept in <config dir>/seat.txt), F10 a mark in the log (press it when something looks
// wrong; bindable as mark_log), F12 screenshot (to the log directory), right mouse drag to look
// around, wheel to zoom, keypad 4/6/8/2 to slew the head, keypad 5 to centre (bindable as
// view_centre). Flight world: Esc the pause menu, and the bindings (defaults: arrows stick, Z/X
// rudder, Page Up/Down throttle, G gear, B speed brake, W wheel brakes, E and Q next and previous
// steerpoint, D the DED's page about it, V the view from behind the next wingman or bandit, Shift+V
// the previous one, P pause without a menu, F2 binding screen). Testbed: Page Up/Down throttle,
// arrows pitch and roll, Pause pause. Console: help, set/get/reset tunables, save FILE, pause,
// resume, timescale X, fullscreen, quit; in the flight world also load FILE (a new flight that
// begins with a snapshot), restart (the last flight from its beginning) and ui reload (read the
// menus again).
//
// Recordings of the flight world replay with
//   viper_headless --world flight --replay FILE
#include "bench_run.hpp"
#include "binding_screen.hpp"
#include "chase_camera.hpp"
#include "departures.hpp"
#include "flights.hpp"
#include "frame_record.hpp"
#include "ground_fires.hpp"
#include "menu.hpp"
#include "menu_tour.hpp"
#include "model_viewer.hpp"
#include "opentrack.hpp"
#include "performance_panel.hpp"
#include "radio_lines.hpp"
#include "seat_panel.hpp"
#include "sound_panel.hpp"
#include "stress_load.hpp"
#include "view.hpp"
#include "weather_sky.hpp"

#include <viper/asset/model.hpp>
#include <viper/asset/png_text.hpp>
#include <viper/audio/device.hpp>
#include <viper/audio/mixer.hpp>
#include <viper/bench/bench.hpp>
#include <viper/core/binary_io.hpp>
#include <viper/core/log.hpp>
#include <viper/core/profile.hpp>
#include <viper/fight/fight.hpp>
#include <viper/fight/flight_world.hpp>
#include <viper/flight/flight.hpp>
#include <viper/flight/route_check.hpp>
#include <viper/fm/f16_stores.hpp>
#include <viper/input/mapper.hpp>
#include <viper/input/sdl_input.hpp>
#include <viper/mission/route.hpp>
#include <viper/platform/platform.hpp>
#include <viper/platform/sim_thread.hpp>
#include <viper/platform/window.hpp>
#include <viper/render/renderer.hpp>
#include <viper/session/session.hpp>
#include <viper/sim/console.hpp>
#include <viper/sim/geo.hpp>
#include <viper/sim/presentation.hpp>
#include <viper/sim/snapshot.hpp>
#include <viper/sim/sun.hpp>
#include <viper/sim/world.hpp>
#include <viper/sound/cockpit_sound.hpp>
#include <viper/terrain/service.hpp>
#include <viper/terrain/theatre.hpp>
#include <viper/testbed/testbed.hpp>
#include <viper/ui/ui.hpp>
#include <viper/world/components.hpp>
#include <viper/xr/xr.hpp>

#include <SDL3/SDL.h>
#include <algorithm>
#include <array>
#include <charconv>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <exception>
#include <filesystem>
#include <format>
#include <fstream>
#include <functional>
#include <imgui.h>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <span>
#include <sstream>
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
namespace session = viper::session;
namespace fight = viper::fight;
namespace input = viper::input;
using Screen = viper::app::Menu::Screen;
using viper::core::LogLevel;
using namespace std::string_view_literals;

struct Options {
    bool testbed = false;
    std::string data_dir = VIPER_SOURCE_DATA_DIR;
    std::string bindings;
    std::uint32_t entities = 1000;
    std::uint64_t seed = 20261215;
    std::string load;
    std::string record;
    std::string acmi;
    platform::WindowOptions window;
    platform::VulkanOptions vulkan;
    std::optional<double> seconds;
    double spike_ms = 0.0;  // 0: no spike log
    bool self_test = false;
    std::string log_dir;
    LogLevel log_level = LogLevel::Info;
    // Rendering.
    std::string theatre;
    bool no_terrain = false;
    double utc_days = viper::world::kDefaultEpochDays;
    std::optional<std::array<double, 5>> air;
    std::array<double, 2> wind{};                                  // from (deg true), knots
    std::array<viper::fm::Store, viper::fm::kStations> loadout{};  // stations 1 to 9
    std::optional<viper::app::FreeCamera> view;
    double fov = 70.0;
    std::array<double, 2> look{0.0, 0.0};  // head yaw, pitch (deg)
    double exposure = 0.0;                 // EV100; 0: automatic
    double render_scale = 1.0;
    std::uint32_t msaa = 4;
    viper::render::DebugView debug_view = viper::render::DebugView::Final;
    bool paused = false;
    bool mirror = false;
    bool no_mirror = false;  // VR only: no window image, no left-eye mirror
    std::uint32_t terrain_slots = 2048;
    std::optional<double> terrain_lod_pixels;  // empty: 3, in the headset 4
    std::optional<bool> terrain_sharp_photos;  // empty: on in the headset
    render::TerrainMesh terrain_mesh = render::TerrainMesh::Adaptive;
    double terrain_mesh_pixels = 1.0;
    std::string terrain_materials;
    std::optional<std::uint16_t> opentrack;
    bool vr = false;
    bool no_eye_mask = false;  // VR only: ignore the runtime's hidden-area mask
    double vr_sharp = 1.0;     // RenderSettings::sharp_to
    bool fly = false;          // at once: --fly, and the options that mean the same
    bool menu = false;         // --menu: the main menu all the same
    bool has_menus = false;
    bool main_menu = false;  // begin there
    std::string screenshot;
    double screenshot_after = 4.0;
    std::string views;  // a file; empty: none
    std::string views_out;
    std::string views_only;
    bool two_eyes = false;
    std::string place_model;
    std::string cockpit;  // cockpit model (.glb)
    viper::mission::Route route;
    bool fight = false;
    viper::fight::Setup bandit;
    int wingmen = 0;
    std::string bandit_model;
    std::string model;  // --model: the viewer
    // Sound.
    bool no_sound = false;
    std::string audio_device;
    double volume_db = 0.0;
    std::string sound_tuning;
    bool sound_bench = false;
    bool bench_cameras_confirmed = false;
    // Benchmark.
    std::uint32_t bench_frames = 0;  // 0: no bench run
    std::string bench_cameras;
    std::string bench_camera;
    std::string bench_sweep_from;
    std::string bench_sweep_to;
    std::string bench_series;
    std::string bench_out;
    std::string bench_commit = "unknown";
    std::string bench_theatre = "unknown";
    double bench_hz = 0.0;
    viper::bench::Camera bench_cam;
    std::optional<viper::bench::Camera> bench_sweep_cam;  // where --bench-sweep ends
    // Stress scene.
    std::string stress;
    double stress_tree_distance = 5000.0;
    double stress_min_pixels = 0.5;
    double stress_tree_far_pixels = 8.0;
    bool stress_verify = false;
    bool stress_shadows = false;
    bool stress_shadow_trees = false;
    bool stress_shadow_freeze = false;
    double stress_shadow_strength = 0.75;
    double stress_shadow_far_texels = 1.0;
    bool stress_shadow_view_cull = true;
    std::uint32_t stress_shadow_size = 2048;
    std::uint32_t stress_shadow_levels = 6;
    std::vector<viper::app::FirePlace> fires;
    // Clouds.
    bool clouds = false;
    double clouds_scale = 0.0;       // 0: the quality's
    std::uint32_t clouds_steps = 0;  // 0: the quality's
    render::clouds::Weather sky = render::clouds::kOfTheTheatre;
    std::uint32_t weather_seed = 1;
    double weather_lively = 1.0;
    std::string weather_climate;  // empty: the closest
    render::clouds::Quality clouds_quality = render::clouds::Quality::Target;
    double clouds_keep = render::RenderSettings{}.clouds_keep;
    bool clouds_far_view = true;
    bool count_triangles = false;
    std::optional<std::array<double, 3>> clouds_look;  // render::clouds::Look
};

// "a,b,c,..." into exactly N numbers.
template <std::size_t N>
std::optional<std::array<double, N>> parse_list(std::string_view s) {
    std::array<double, N> out{};
    for (std::size_t i = 0; i < N; ++i) {
        const std::size_t comma = s.find(',');
        const std::string_view part = s.substr(0, comma);
        const auto [ptr, ec] = std::from_chars(part.data(), part.data() + part.size(), out[i]);
        if (ec != std::errc{} || ptr != part.data() + part.size()) {
            return std::nullopt;
        }
        if ((comma == std::string_view::npos) != (i + 1 == N)) {
            return std::nullopt;
        }
        s.remove_prefix(comma == std::string_view::npos ? s.size() : comma + 1);
    }
    return out;
}

template <typename T>
bool parse_number(std::string_view s, T& out) {
    const auto [ptr, ec] = std::from_chars(s.data(), s.data() + s.size(), out);
    return ec == std::errc{} && ptr == s.data() + s.size();
}

std::optional<std::string> read_file(const std::filesystem::path& path) {
    std::ifstream file(path, std::ios::binary);
    if (!file) {
        std::fprintf(stderr, "cannot open %s\n", path.string().c_str());
        return std::nullopt;
    }
    std::ostringstream text;
    text << file.rdbuf();
    return text.str();
}

// What can change while the app runs, and so be different from view to view.
bool of_a_view(std::string_view option) {
    static constexpr std::array kThese{"--view"sv,
                                       "--like"sv,
                                       "--fov"sv,
                                       "--look"sv,
                                       "--utc"sv,
                                       "--date"sv,
                                       "--exposure"sv,
                                       "--debug-view"sv,
                                       "--msaa"sv,
                                       "--render-scale"sv,
                                       "--vr-sharp"sv,
                                       "--terrain-mesh"sv,
                                       "--terrain-mesh-pixels"sv,
                                       "--terrain-lod-pixels"sv};
    return option.starts_with("--clouds") || option.starts_with("--no-clouds") ||
           std::find(kThese.begin(), kThese.end(), option) != kThese.end();
}

// What someone wants to see at once, or what runs with nobody there: without the main menu.
bool flies_at_once(std::string_view option) {
    static constexpr std::array kThese{
        "--fly"sv,        "--air"sv,        "--load"sv,      "--fight"sv, "--record"sv,
        "--acmi"sv,       "--view"sv,       "--like"sv,      "--look"sv,  "--place-model"sv,
        "--two-eyes"sv,   "--testbed"sv,    "--model"sv,     "--vr"sv,    "--paused"sv,
        "--seconds"sv,    "--screenshot"sv, "--self-test"sv, "--bench"sv, "--views"sv,
        "--sound-bench"sv};
    return std::find(kThese.begin(), kThese.end(), option) != kThese.end();
}

// Reads options into `o`; false (printed) if there is anything wrong. `view_only`: none but those
// of_a_view.
bool parse_options(std::span<const std::string> args, bool view_only, Options& o) {
    for (std::size_t i = 0; i < args.size(); ++i) {
        const std::string& name = args[i];
        const std::string_view a = name;
        if (view_only && !of_a_view(a)) {
            std::fprintf(stderr, "%s is not an option of a view\n", name.c_str());
            return false;
        }
        const auto value = [&]() -> std::string_view {
            if (i + 1 >= args.size()) {
                std::fprintf(stderr, "%s needs a value\n", name.c_str());
                return {};
            }
            return args[++i];
        };
        bool ok = true;
        o.fly = o.fly || flies_at_once(a);
        if (a == "--testbed") {
            o.testbed = true;
        } else if (a == "--fly") {
            // see flies_at_once()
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
        } else if (a == "--acmi") {
            o.acmi = value();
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
        } else if (a == "--spike-ms") {
            ok = parse_number(value(), o.spike_ms) && o.spike_ms >= 0.0;
        } else if (a == "--self-test") {
            o.self_test = true;
        } else if (a == "--log-dir") {
            o.log_dir = value();
        } else if (a == "--log-level") {
            ok = viper::core::parse_log_level(value(), o.log_level);
        } else if (a == "--theatre") {
            o.theatre = value();
        } else if (a == "--no-terrain") {
            o.no_terrain = true;
        } else if (a == "--utc" || a == "--date") {
            const auto d = viper::app::parse_utc(value());
            ok = d.has_value();
            o.utc_days = d.value_or(o.utc_days);
        } else if (a == "--air") {
            o.air = parse_list<5>(value());
            ok = o.air.has_value();
        } else if (a == "--loadout") {
            const auto l = viper::fm::parse_loadout(value());
            ok = l.has_value();
            o.loadout = l.value_or(o.loadout);
        } else if (a == "--wind") {
            const auto v = parse_list<2>(value());
            ok = v.has_value() && (*v)[0] >= 0.0 && (*v)[0] <= 360.0 && (*v)[1] >= 0.0 &&
                 (*v)[1] <= 150.0;
            o.wind = v.value_or(o.wind);
        } else if (a == "--view") {
            // Five values, or six with the roll.
            const std::string_view text = value();
            const auto v = parse_list<5>(text);
            const auto r = parse_list<6>(text);
            ok = v.has_value() || r.has_value();
            if (v) {
                o.view = viper::app::FreeCamera{(*v)[0], (*v)[1], (*v)[2], (*v)[3], (*v)[4]};
            } else if (r) {
                o.view =
                    viper::app::FreeCamera{(*r)[0], (*r)[1], (*r)[2], (*r)[3], (*r)[4], (*r)[5]};
            }
        } else if (a == "--mirror") {
            o.mirror = true;
        } else if (a == "--no-mirror") {
            o.no_mirror = true;
        } else if (a == "--look") {
            const auto v = parse_list<2>(value());
            ok = v.has_value() && std::abs((*v)[0]) <= 170.0 && (*v)[1] >= -60.0 && (*v)[1] <= 89.0;
            o.look = v.value_or(o.look);
        } else if (a == "--fov") {
            ok = parse_number(value(), o.fov) && o.fov >= 10.0 && o.fov <= 120.0;
        } else if (a == "--exposure") {
            ok = parse_number(value(), o.exposure) && o.exposure >= -6.0 && o.exposure <= 20.0;
        } else if (a == "--debug-view") {
            const auto v = viper::render::parse_debug_view(value());
            ok = v.has_value();
            o.debug_view = v.value_or(o.debug_view);
        } else if (a == "--no-sound") {
            o.no_sound = true;
        } else if (a == "--audio-device") {
            o.audio_device = value();
        } else if (a == "--volume") {
            ok = parse_number(value(), o.volume_db) && o.volume_db >= -60.0 && o.volume_db <= 12.0;
        } else if (a == "--sound-tuning") {
            o.sound_tuning = value();
        } else if (a == "--sound-bench") {
            o.sound_bench = true;
        } else if (a == "--stress") {
            o.stress = value();
            ok = !o.stress.empty();
        } else if (a == "--stress-tree-distance") {
            ok = parse_number(value(), o.stress_tree_distance) && o.stress_tree_distance >= 0.0;
        } else if (a == "--stress-min-pixels") {
            ok = parse_number(value(), o.stress_min_pixels) && o.stress_min_pixels >= 0.0 &&
                 o.stress_min_pixels <= 50.0;
        } else if (a == "--stress-tree-far-pixels") {
            ok = parse_number(value(), o.stress_tree_far_pixels) &&
                 o.stress_tree_far_pixels >= 0.0 && o.stress_tree_far_pixels <= 200.0;
        } else if (a == "--stress-verify") {
            o.stress_verify = true;
        } else if (a == "--stress-shadows") {
            o.stress_shadows = true;
        } else if (a == "--stress-shadow-trees") {
            o.stress_shadow_trees = true;
        } else if (a == "--stress-shadow-freeze") {
            o.stress_shadow_freeze = true;
        } else if (a == "--stress-shadow-strength") {
            ok = parse_number(value(), o.stress_shadow_strength) &&
                 o.stress_shadow_strength >= 0.0 && o.stress_shadow_strength <= 1.0;
        } else if (a == "--no-stress-shadow-view-cull") {
            o.stress_shadow_view_cull = false;
        } else if (a == "--stress-shadow-far-texels") {
            ok = parse_number(value(), o.stress_shadow_far_texels) &&
                 o.stress_shadow_far_texels >= 1.0 && o.stress_shadow_far_texels <= 8.0;
        } else if (a == "--stress-shadow-size") {
            ok = parse_number(value(), o.stress_shadow_size) &&
                 (o.stress_shadow_size == 1024 || o.stress_shadow_size == 2048 ||
                  o.stress_shadow_size == 4096);
        } else if (a == "--stress-shadow-levels") {
            ok = parse_number(value(), o.stress_shadow_levels) && o.stress_shadow_levels >= 1 &&
                 o.stress_shadow_levels <= 6;
        } else if (a == "--clouds") {
            o.clouds = true;
        } else if (a == "--clouds-scale") {
            // 0.25 is the floor: below it a march pixel covers more than the
            // 4-pixel nearest-depth footprint the march caps at, so a cockpit
            // edge inside a footprint could be missed and cloud drawn over it.
            ok = parse_number(value(), o.clouds_scale) && o.clouds_scale >= 0.25 &&
                 o.clouds_scale <= 1.0;
        } else if (a == "--clouds-steps") {
            ok = parse_number(value(), o.clouds_steps) && o.clouds_steps >= 4 &&
                 o.clouds_steps <= render::clouds::kMostSteps;
        } else if (a == "--clouds-quality") {
            const auto quality = render::clouds::parse_quality(value());
            ok = quality.has_value();
            o.clouds_quality = quality.value_or(o.clouds_quality);
        } else if (a == "--clouds-keep") {
            ok = parse_number(value(), o.clouds_keep) && o.clouds_keep >= 0.0 &&
                 o.clouds_keep <= 0.98;
        } else if (a == "--clouds-look") {
            o.clouds_look = parse_list<3>(value());
            ok = o.clouds_look.has_value();
        } else if (a == "--count-triangles") {
            o.count_triangles = true;
        } else if (a == "--no-clouds-far-view") {
            o.clouds_far_view = false;
        } else if (a == "--clouds-weather") {
            const auto sky = render::clouds::parse_weather(value());
            ok = sky.has_value();
            o.sky = sky.value_or(o.sky);
            o.clouds = true;
        } else if (a == "--weather") {
            ok = parse_number(value(), o.weather_seed);
            o.sky = render::clouds::kOfTheTheatre;
            o.clouds = true;
        } else if (a == "--weather-climate") {
            o.weather_climate = value();
        } else if (a == "--weather-lively") {
            ok = parse_number(value(), o.weather_lively) && o.weather_lively >= 0.25 &&
                 o.weather_lively <= 3.0;
        } else if (a == "--bench") {
            ok = parse_number(value(), o.bench_frames) && o.bench_frames > 0;
        } else if (a == "--bench-cameras") {
            o.bench_cameras = value();
        } else if (a == "--bench-camera") {
            o.bench_camera = value();
        } else if (a == "--bench-sweep") {
            o.bench_sweep_from = value();
            o.bench_sweep_to = value();
            ok = !o.bench_sweep_from.empty() && !o.bench_sweep_to.empty();
        } else if (a == "--bench-series") {
            o.bench_series = value();
            ok = !o.bench_series.empty();
        } else if (a == "--bench-out") {
            o.bench_out = value();
        } else if (a == "--bench-commit") {
            o.bench_commit = value();
        } else if (a == "--bench-theatre") {
            o.bench_theatre = value();
        } else if (a == "--bench-hz") {
            ok = parse_number(value(), o.bench_hz) && o.bench_hz > 0.0;
        } else if (a == "--paused") {
            o.paused = true;
        } else if (a == "--msaa") {
            ok = parse_number(value(), o.msaa) &&
                 (o.msaa == 1 || o.msaa == 2 || o.msaa == 4 || o.msaa == 8);
        } else if (a == "--render-scale") {
            ok = parse_number(value(), o.render_scale) && o.render_scale >= 0.25 &&
                 o.render_scale <= 2.0;
        } else if (a == "--terrain-materials") {
            o.terrain_materials = value();
        } else if (a == "--terrain-lod-pixels") {
            double pixels = 0.0;
            ok = parse_number(value(), pixels) && pixels >= 1.0 && pixels <= 16.0;
            o.terrain_lod_pixels = pixels;
        } else if (a == "--terrain-mesh") {
            const auto mesh = render::parse_terrain_mesh(value());
            ok = mesh.has_value();
            o.terrain_mesh = mesh.value_or(o.terrain_mesh);
        } else if (a == "--terrain-mesh-pixels") {
            ok = parse_number(value(), o.terrain_mesh_pixels) && o.terrain_mesh_pixels >= 0.25 &&
                 o.terrain_mesh_pixels <= 8.0;
        } else if (a == "--terrain-sharp-photos") {
            const std::string_view v = value();
            ok = v == "on" || v == "off";
            o.terrain_sharp_photos = v == "on";
        } else if (a == "--terrain-slots") {
            ok = parse_number(value(), o.terrain_slots) && o.terrain_slots >= 64;
        } else if (a == "--opentrack") {
            std::uint16_t port = 4242;
            if (i + 1 < args.size() && !args[i + 1].starts_with('-')) {
                ok = parse_number(std::string_view{args[++i]}, port);
            }
            o.opentrack = port;
        } else if (a == "--vr") {
            o.vr = true;
        } else if (a == "--no-eye-mask") {
            o.no_eye_mask = true;
        } else if (a == "--vr-sharp") {
            ok = parse_number(value(), o.vr_sharp) && o.vr_sharp >= 0.3 && o.vr_sharp <= 1.0;
        } else if (a == "--menu") {
            o.menu = true;
        } else if (a == "--fires") {
            const auto around = viper::app::fires_around_las_vegas();
            o.fires.insert(o.fires.end(), around.begin(), around.end());
        } else if (a == "--fire") {
            const auto v = parse_list<4>(value());
            ok = v.has_value() && (*v)[2] >= 1.0 && (*v)[2] <= 200.0 && (*v)[3] >= 0.0 &&
                 (*v)[3] <= 1.0;
            if (ok) {
                o.fires.push_back({(*v)[0], (*v)[1], (*v)[2], (*v)[3]});
            }
        } else if (a == "--route") {
            std::string error;
            const auto plan = viper::mission::load_plan(value(), error);
            flight::Spawn begin;
            begin.epoch_days = o.utc_days;
            begin.wind_from_deg = o.wind[0];
            begin.wind_kt = o.wind[1];
            begin.loadout = o.loadout;
            if (plan) {
                error = flight::set_conditions(begin, plan->flight);
            }
            if (!plan || !error.empty()) {
                std::fprintf(stderr, "%s\n", error.c_str());
                return false;
            }
            o.route = plan->route;
            o.utc_days = begin.epoch_days;
            o.wind = {begin.wind_from_deg, begin.wind_kt};
            o.loadout = begin.loadout;
        } else if (a == "--fight") {
            o.fight = true;
        } else if (a == "--bandit") {
            const std::optional<fight::Setup> bandit = fight::parse_bandit(value());
            ok = bandit.has_value();
            o.bandit = bandit.value_or(o.bandit);
        } else if (a == "--wingman") {
            o.wingmen = 1;
            if (i + 1 < args.size() && parse_number(std::string_view{args[i + 1]}, o.wingmen)) {
                ++i;
            }
            ok = o.wingmen >= 1 && o.wingmen <= fight::kMostWingmen;
        } else if (a == "--bandit-model") {
            o.bandit_model = value();
        } else if (a == "--place-model") {
            o.place_model = value();
        } else if (a == "--cockpit") {
            o.cockpit = value();
        } else if (a == "--model") {
            o.model = value();
        } else if (a == "--screenshot") {
            o.screenshot = value();
        } else if (a == "--screenshot-after") {
            ok = parse_number(value(), o.screenshot_after) && o.screenshot_after >= 0.0;
        } else if (a == "--like") {
            const std::optional<std::string> picture = read_file(value());
            const std::optional<std::string> about =
                picture
                    ? viper::asset::png_text(
                          {reinterpret_cast<const std::uint8_t*>(picture->data()), picture->size()},
                          "viper")
                    : std::nullopt;
            if (picture && !about) {
                std::fprintf(stderr, "that picture does not say what it shows\n");
            }
            ok = about && parse_options(viper::bench::split_words(*about), true, o);
        } else if (a == "--views") {
            o.views = value();
            ok = !o.views.empty();
        } else if (a == "--views-out") {
            o.views_out = value();
        } else if (a == "--views-only") {
            o.views_only = value();
        } else if (a == "--size") {
            const std::string_view v = value();
            const std::size_t x = v.find('x');
            ok = x != std::string_view::npos && parse_number(v.substr(0, x), o.window.width) &&
                 parse_number(v.substr(x + 1), o.window.height) && o.window.width >= 64 &&
                 o.window.height >= 64 && o.window.width <= 8192 && o.window.height <= 8192;
        } else if (a == "--two-eyes") {
            o.two_eyes = true;
            o.window.width = o.window.height = 3560;
        } else if (a == "--help" || a == "-h") {
            std::fprintf(stderr, "see apps/viper/main.cpp for options\n");
            return false;
        } else {
            std::fprintf(stderr, "unknown option %s\n", name.c_str());
            return false;
        }
        if (!ok) {
            std::fprintf(stderr, "bad value for %s\n", name.c_str());
            return false;
        }
    }
    return true;
}

// The command line.
std::optional<Options> parse_args(int argc, char** argv) {
    Options o;
    const std::vector<std::string> args(argv + 1, argv + argc);
    if (!parse_options(args, false, o)) {
        return std::nullopt;
    }
    if (o.stress_shadows && o.stress.empty()) {
        std::fprintf(stderr, "--stress-shadows needs --stress ID\n");
        return std::nullopt;
    }
    const bool sweep = !o.bench_sweep_from.empty();
    if (o.bench_frames == 0 && (sweep || !o.bench_series.empty())) {
        std::fprintf(stderr, "--bench-sweep and --bench-series need --bench N\n");
        return std::nullopt;
    }
    if (sweep && (!o.bench_camera.empty() || o.view)) {
        std::fprintf(stderr, "--bench-sweep cannot be combined with --bench-camera or --view\n");
        return std::nullopt;
    }
    if (o.bench_frames > 0) {
        if (o.bench_out.empty()) {
            std::fprintf(stderr, "--bench needs --bench-out FILE\n");
            return std::nullopt;
        }
        const std::optional<std::string> text = read_file(o.bench_cameras);
        if (!text) {
            return std::nullopt;
        }
        const auto set = viper::bench::parse_cameras(*text);
        if (!set) {
            std::fprintf(stderr, "--bench-cameras %s could not be parsed\n",
                         o.bench_cameras.c_str());
            return std::nullopt;
        }
        const auto find = [&](const std::string& name) -> std::optional<viper::bench::Camera> {
            const auto it = std::find_if(set->cameras.begin(), set->cameras.end(),
                                         [&](const auto& c) { return c.name == name; });
            if (it == set->cameras.end()) {
                std::fprintf(stderr, "no camera %s in %s\n", name.c_str(), o.bench_cameras.c_str());
                return std::nullopt;
            }
            return *it;
        };
        const auto cam = find(sweep ? o.bench_sweep_from : o.bench_camera);
        if (!cam) {
            return std::nullopt;
        }
        if (sweep) {
            o.bench_sweep_cam = find(o.bench_sweep_to);
            if (!o.bench_sweep_cam) {
                return std::nullopt;
            }
        }
        o.bench_cam = *cam;
        o.bench_cameras_confirmed = set->confirmed;
        o.air = std::array<double, 5>{cam->lat_deg, cam->lon_deg, cam->altitude_ft,
                                      cam->heading_deg, cam->speed_kt};
        o.paused = true;
        o.vulkan.vsync = false;
        if (o.exposure == 0.0) {
            o.exposure =
                14.0;  // a fixed value: automatic exposure adapts, and so would the pass costs
        }
    }
    if (!o.views.empty()) {
        if (o.views_out.empty() || o.bench_frames > 0 || !o.screenshot.empty() || o.vr) {
            std::fprintf(stderr,
                         "--views needs --views-out DIR, and goes without --bench, "
                         "--screenshot and --vr\n");
            return std::nullopt;
        }
        o.paused = true;
        o.vulkan.vsync = false;
    }
    if (o.fight && !o.air && !o.testbed) {
        o.air = viper::app::kNorthRanges;
    }
    if (!o.model.empty()) {
        // The viewer: the testbed world (one dummy aircraft), sky only unless
        // a theatre was asked for; the model is loaded like --place-model.
        o.testbed = true;
        o.entities = 1;
        o.no_terrain = o.theatre.empty();
        o.place_model = o.model;
    }
    if (o.testbed && (!o.record.empty() || !o.acmi.empty())) {
        std::fprintf(stderr,
                     "--record and --acmi are for flights (viper_headless also records the "
                     "testbed)\n");
        return std::nullopt;
    }
    if (o.menu && (o.testbed || o.vr || o.air || !o.load.empty() || !o.views.empty())) {
        std::fprintf(stderr,
                     "--menu has flights and a camera of its own: it goes without --air, --fight, "
                     "--load, --bench, --views, --testbed, --model and --vr\n");
        return std::nullopt;
    }
    // Cameras, viewers and runs with nobody there do without menus, and for now the headset.
    const bool camera = o.view || o.two_eyes;
    const bool nobody_there =
        o.self_test || o.seconds || !o.screenshot.empty() || !o.views.empty() || o.bench_frames > 0;
    o.has_menus = o.menu || !(o.testbed || o.vr || camera || nobody_there);
    o.main_menu = o.has_menus && (o.menu || !o.fly);
    return o;
}

// One line of --views: the command line's options, and its own on top.
struct NamedView {
    std::string name;
    Options options;
};

// None without --views. Nullopt (printed) if there is anything wrong with the file.
std::optional<std::vector<NamedView>> read_views(const Options& o) {
    std::vector<NamedView> views;
    if (o.views.empty()) {
        return views;
    }
    const std::optional<std::string> text = read_file(o.views);
    if (!text) {
        return std::nullopt;
    }
    const auto lines = viper::bench::parse_views(*text);
    if (!lines) {
        std::fprintf(stderr, "--views %s: a name twice, or one that no file can have\n",
                     o.views.c_str());
        return std::nullopt;
    }
    const auto wanted = [&](std::string_view name) {
        std::string_view only = o.views_only;
        bool found = only.empty();
        while (!found && !only.empty()) {
            const std::string_view part = only.substr(0, only.find(','));
            only.remove_prefix(std::min(part.size() + 1, only.size()));
            found = name.find(part) != std::string_view::npos;
        }
        return found;
    };
    for (const viper::bench::View& line : *lines) {
        NamedView v{line.name, o};
        if (!parse_options(line.options, true, v.options)) {
            std::fprintf(stderr, "in view %s of %s\n", line.name.c_str(), o.views.c_str());
            return std::nullopt;
        }
        if (wanted(v.name)) {
            views.push_back(std::move(v));
        }
    }
    if (views.empty()) {
        std::fprintf(stderr, "--views %s: no view\n", o.views.c_str());
        return std::nullopt;
    }
    return views;
}

// `headset`: it is drawn for one.
render::RenderSettings render_settings(const Options& o, bool headset) {
    render::RenderSettings settings;
    settings.fixed_ev100 = o.exposure;
    settings.render_scale = o.render_scale;
    settings.sharp_to = o.vr_sharp;
    settings.msaa = o.msaa;
    settings.debug_view = o.debug_view;
    // A headset eye has several times a monitor's pixels, so a finer mesh can want
    // more nodes than there are slots, and then the finest ones never load. At 4
    // with sharp photos (8 photo pixels a cell, 4 at a level's near end) no photo
    // pixel is wider than a screen pixel, unless the imagery itself ends there.
    settings.terrain_lod_pixels = o.terrain_lod_pixels.value_or(headset ? 4.0 : 3.0);
    settings.terrain_mesh = o.terrain_mesh;
    settings.terrain_mesh_pixels = o.terrain_mesh_pixels;
    settings.stress_tree_distance_m = o.stress_tree_distance;
    settings.stress_min_pixels = o.stress_min_pixels;
    settings.stress_tree_far_pixels = o.stress_tree_far_pixels;
    settings.stress_shadows = o.stress_shadows;
    settings.stress_shadow_trees = o.stress_shadow_trees;
    settings.stress_shadow_freeze = o.stress_shadow_freeze;
    settings.stress_shadow_strength = o.stress_shadow_strength;
    settings.stress_shadow_view_cull = o.stress_shadow_view_cull;
    settings.stress_shadow_far_texels = o.stress_shadow_far_texels;
    settings.stress_shadow_size = o.stress_shadow_size;
    settings.stress_shadow_levels = o.stress_shadow_levels;
    settings.clouds_on = o.clouds;
    settings.clouds_march_scale = o.clouds_scale;
    settings.clouds_steps = o.clouds_steps;
    settings.clouds_quality = o.clouds_quality;
    settings.clouds_keep = o.clouds_keep;
    settings.clouds_far_view = o.clouds_far_view;
    settings.count_triangles = o.count_triangles;
    if (o.clouds_look) {
        settings.clouds_look = {static_cast<float>((*o.clouds_look)[0]),
                                static_cast<float>((*o.clouds_look)[1]),
                                static_cast<float>((*o.clouds_look)[2])};
    }
    return settings;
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

// The options that show this scene again (--like, --views). `days`: its date.
std::string view_text(const render::Scene& scene, double days, double ev100,
                      const render::clouds::Weather& sky) {
    const viper::app::FreeCamera c = viper::app::free_camera(scene.views[0]);
    const render::Fov& fov = scene.views[0].fov;
    const render::RenderSettings& s = scene.settings;
    std::string text = std::format(
        "--view {:.7f},{:.7f},{:.2f},{:.3f},{:.3f},{:.3f} --fov {:.3f} --utc {} --exposure {:.3f}",
        c.lat_deg, c.lon_deg, c.alt_ft, c.heading_deg, c.pitch_deg, c.roll_deg,
        (std::atan(fov.up) + std::atan(fov.down)) * 57.29577951308232,
        sim::utc_text(days).substr(0, 19), ev100 - s.exposure_compensation);
    if (s.clouds_on) {
        text += std::format(" --clouds-weather {} --clouds-quality {}",
                            render::clouds::weather_text(sky),
                            render::clouds::quality_name(s.clouds_quality));
    }
    return text;
}

// Begin a flight with a saved snapshot.
sim::LoadResult load_flight(viper::app::Flights& flights, const std::filesystem::path& file) {
    std::vector<std::uint8_t> state;
    if (!viper::core::read_file(file, state)) {
        return {.ok = false, .error = "the file cannot be read", .warnings = {}};
    }
    return flights.begin(std::move(state));
}

// How the flight that the command line asks for begins.
fight::Start start_of(const Options& o, const viper::terrain::EnvironmentService* env) {
    fight::Start start;
    start.seed = o.seed;
    start.spawn.epoch_days = o.utc_days;
    start.spawn.wind_from_deg = o.wind[0];
    start.spawn.wind_kt = o.wind[1];
    start.spawn.loadout = o.loadout;
    if (o.air) {
        viper::app::begin_in_the_air(start, *o.air, env);
    } else {
        viper::app::begin_on_the_runway(start, env);
    }
    start.route = o.route;
    if (o.fight) {
        start.bandit = o.bandit;
    }
    start.wingmen = o.wingmen;
    return start;
}

sim::LoadResult begin_flight(viper::app::Flights& flights, const fight::Start& start,
                             const std::string& data_dir,
                             const viper::terrain::EnvironmentService* env) {
    try {
        return flights.begin(fight::start_state(start, data_dir, env));
    } catch (const std::exception& e) {
        return {.ok = false, .error = e.what(), .warnings = {}};
    }
}

void set_eye_mask(render::Renderer& renderer, const viper::xr::HiddenMesh& mesh) {
    std::array<std::vector<render::float2>, 2> eyes;
    for (std::size_t i = 0; i < 2; ++i) {
        for (const viper::xr::TangentPoint p : mesh.eyes[i]) {
            eyes[i].push_back({p.x, p.y});
        }
    }
    renderer.set_eye_mask(eyes[0], eyes[1]);
}

}  // namespace

int main(int argc, char** argv) {
    const auto parsed = parse_args(argc, argv);
    if (!parsed) {
        return 2;
    }
    const Options& o = *parsed;
    const std::optional<std::vector<NamedView>> views = read_views(o);
    if (!views) {
        return 2;
    }

    platform::SessionOptions so;
    so.app_name = "viper";
    so.log_dir = o.log_dir;
    so.console_level = o.log_level;
    so.args.assign(argv, argv + argc);
    const platform::Session session{so};

    // The baked theatre: the jet's ground (DR-12) and the terrain the renderer draws.
    std::filesystem::path theatre_dir;
    if (!o.no_terrain) {
        if (!o.theatre.empty()) {
            theatre_dir = o.theatre;
        } else if (const char* env = std::getenv("VIPER_THEATRE"); env != nullptr && *env != 0) {
            theatre_dir = env;
        } else if (std::error_code ec; std::filesystem::exists(
                       platform::cache_dir() / "out" / "nevada" / "theatre.vtx", ec)) {
            theatre_dir = platform::cache_dir() / "out" / "nevada";
        } else {
            theatre_dir = std::filesystem::path{o.data_dir} / "terrain" / "nellis-test";
        }
    }
    viper::terrain::Theatre theatre;
    std::unique_ptr<viper::terrain::EnvironmentService> environment;
    if (!theatre_dir.empty()) {
        std::string error;
        if (theatre.open(theatre_dir, error)) {
            environment = std::make_unique<viper::terrain::EnvironmentService>(theatre);
            VIPER_LOG_INFO("app", "theatre {} from {}", theatre.name(), theatre_dir.string());
        } else {
            VIPER_LOG_WARN("app", "no terrain: cannot open theatre {}: {}", theatre_dir.string(),
                           error);
            theatre_dir.clear();
        }
    }

    sim::World world{o.seed};
    std::unique_ptr<fight::FlightWorld> flying;  // null: the testbed
    std::unique_ptr<viper::app::Flights> flights;
    sim::LoadResult begun;
    if (o.testbed && o.load.empty()) {
        testbed::setup(world, {.entities = o.entities});
        begun.ok = true;
    } else if (o.testbed) {
        testbed::register_types(world);
        begun = sim::load_snapshot_file(world, o.load);
    } else {
        try {
            flying = std::make_unique<fight::FlightWorld>(world, o.data_dir, environment.get());
            flights = std::make_unique<viper::app::Flights>(
                world, *flying, viper::app::Flights::Files{o.record, o.acmi});
            if (!o.load.empty()) {
                begun = load_flight(*flights, o.load);
            } else if (o.main_menu) {
                // The jet waits on the runway. No flight has begun: nothing is recorded.
                begun = flying->session.load_snapshot(
                    world, fight::start_state(start_of(o, environment.get()), o.data_dir,
                                              environment.get()));
            } else {
                begun = begin_flight(*flights, start_of(o, environment.get()), o.data_dir,
                                     environment.get());
            }
        } catch (const std::exception& e) {
            VIPER_LOG_ERROR("app", "cannot set up the flight world: {}", e.what());
            return 2;
        }
    }
    if (!begun.ok) {
        VIPER_LOG_ERROR("app", "cannot start {}: {}",
                        o.load.empty() ? "the flight" : o.load.c_str(), begun.error);
        return 1;
    }
    session::Session* const combat = flying ? &flying->session : nullptr;
    flight::Flight* const game = flying ? &flying->session.flight : nullptr;
    VIPER_LOG_INFO("app", "{} world: seed {}, tick {}, {} entities", game ? "flight" : "testbed",
                   world.seed(), world.tick(), world.ecs().alive_count());

    platform::Window window{o.window};
    if (!window.ok()) {
        return 1;
    }
    // VR: the OpenXR runtime first; it creates the Vulkan instance and
    // device (on the headset's GPU). Without a runtime or headset: flat screen.
    std::unique_ptr<viper::xr::Runtime> xr_runtime;
    platform::VulkanOptions vulkan_options = o.vulkan;
    if (o.vr) {
        xr_runtime = viper::xr::Runtime::create(false);
        if (xr_runtime) {
            vulkan_options.hooks = &xr_runtime->vulkan_hooks();
            // The window only mirrors the left eye in VR; its present must
            // not pace the headset frame (a FIFO present can block until the
            // monitor is ready, delaying xrEndFrame). The mirror may tear on
            // a surface without MAILBOX; the lenses do not.
            vulkan_options.vsync = false;
        } else {
            VIPER_LOG_WARN("app", "--vr: no OpenXR runtime or headset; flat screen only");
        }
    }
    platform::VulkanDevice device{window, vulkan_options};
    if (!device.ok()) {
        return 1;
    }
    render::RendererOptions ropt;
    ropt.theatre = theatre_dir;
    ropt.mirror = !o.no_mirror;
    ropt.pipeline_cache_dir = platform::cache_dir() / "pipelines";
    ropt.terrain.slots = o.terrain_slots;
    const bool headset = xr_runtime != nullptr || o.two_eyes;
    ropt.terrain.lod_pixels = render_settings(o, headset).terrain_lod_pixels;
    ropt.terrain.sharp_photos = o.terrain_sharp_photos.value_or(headset);
    if (o.terrain_materials.empty()) {
        std::error_code ec;
        const std::filesystem::path built = platform::cache_dir() / "materials" / "terrain.vmt";
        if (std::filesystem::exists(built, ec)) {
            ropt.terrain.materials = built;
        }
    } else if (o.terrain_materials != "none") {
        ropt.terrain.materials = o.terrain_materials;
    }
    std::unique_ptr<render::Renderer> renderer =
        std::make_unique<render::Renderer>(window, device, ropt);
    if (!renderer->ok()) {
        return 1;
    }
    // --place-model: loaded now, placed ahead of the first view's first frame.
    std::optional<render::ModelInstance> placed_model;
    bool model_placed = false;
    std::unique_ptr<viper::app::ModelViewer> model_viewer;  // --model
    if (!o.place_model.empty()) {
        viper::asset::Model model;
        std::string error;
        if (!viper::asset::load_model(std::filesystem::path(o.place_model), model, error)) {
            VIPER_LOG_ERROR("app", "--place-model: {}", error);
            return 2;
        }
        const auto id = renderer->add_model(model, o.place_model);
        if (!id) {
            return 5;
        }
        placed_model.emplace();
        placed_model->model = *id;
        if (!o.model.empty()) {
            model_viewer = std::make_unique<viper::app::ModelViewer>(model, *id);
            VIPER_LOG_INFO("app", "--model {}: {}", o.model, model_viewer->summary());
        }
    }
    // The models tools/art/import_f16.py made, unless others are named; free cameras and
    // benchmarks do without them.
    const bool pilot_view = !o.view && o.bench_frames == 0 && o.model.empty();
    const auto model_file = [&](const std::string& named, const char* built) -> std::string {
        if (named == "none") {
            return {};
        }
        std::error_code ec;
        const std::filesystem::path file = platform::cache_dir() / "models" / built;
        return named.empty() && pilot_view && std::filesystem::exists(file, ec) ? file.string()
                                                                                : named;
    };
    const std::string cockpit_file = model_file(o.cockpit, "f16c_cockpit.glb");
    const std::string bandit_file = o.fight || o.wingmen > 0 || !o.load.empty() || o.has_menus
                                        ? model_file(o.bandit_model, "f16c.glb")
                                        : o.bandit_model;
    // --cockpit: drawn in the aircraft's frame every frame; the eye moves to
    // its pt_eye_design.
    std::optional<render::ModelId> cockpit_model;
    std::optional<sim::Vec3> cockpit_eye;
    if (!cockpit_file.empty()) {
        viper::asset::Model model;
        std::string error;
        if (!viper::asset::load_model(cockpit_file, model, error)) {
            VIPER_LOG_ERROR("app", "--cockpit: {}", error);
            return 2;
        }
        cockpit_model = renderer->add_model(model, cockpit_file);
        if (!cockpit_model) {
            return 5;
        }
        if (const int eye = model.find("pt_eye_design"); eye >= 0) {
            const std::array<float, 16> m = model.world_matrix(eye);
            cockpit_eye = sim::Vec3{static_cast<double>(m[12]), static_cast<double>(m[13]),
                                    static_cast<double>(m[14])};
            VIPER_LOG_INFO(
                "app", "cockpit: design eye ({:.3f}, {:.3f}, {:.3f}) m from the reference point",
                cockpit_eye->x, cockpit_eye->y, cockpit_eye->z);
        } else {
            VIPER_LOG_WARN("app", "--cockpit: no pt_eye_design; keeping the engine's eye");
        }
    }
    // --bandit-model: every other aircraft drawn with it.
    std::optional<render::ModelId> bandit_model;
    if (!bandit_file.empty()) {
        viper::asset::Model model;
        std::string error;
        if (viper::asset::load_model(bandit_file, model, error)) {
            bandit_model = renderer->add_model(model, bandit_file);
            if (!bandit_model) {
                return 5;
            }
        } else if (o.bandit_model.empty()) {
            VIPER_LOG_WARN("app", "other aircraft are not drawn: {}", error);
        } else {
            VIPER_LOG_ERROR("app", "--bandit-model: {}", error);
            return 2;
        }
    }
    std::unique_ptr<viper::xr::Session> xr_session;
    if (xr_runtime) {
        xr_session = viper::xr::Session::create(*xr_runtime, device);
        if (!xr_session) {
            VIPER_LOG_WARN("app", "--vr: no OpenXR session; flat screen only");
        }
    }

    std::uint64_t eye_mask_revision = 0;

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

    // Sound (plan B): the cockpit sound fed by the sim thread through a
    // lock-free mailbox, mixed and played on SDL's audio thread. Declared
    // after the window (SDL) and before the sim thread, so the device stops
    // before the sound it plays and the sim thread before the sound it feeds.
    std::unique_ptr<viper::sound::CockpitSound> cockpit_sound;
    std::unique_ptr<viper::audio::Mixer> mixer;
    std::unique_ptr<viper::audio::Device> audio_device;
    std::unique_ptr<viper::app::SoundPanel> sound_panel;
    if (game && !o.no_sound) {
        cockpit_sound = std::make_unique<viper::sound::CockpitSound>();
        mixer = std::make_unique<viper::audio::Mixer>();
        mixer->add(*cockpit_sound);
        mixer->set_volume(viper::audio::db_to_gain(static_cast<float>(o.volume_db)));
        audio_device = std::make_unique<viper::audio::Device>(
            *mixer, viper::audio::Device::Options{.name = o.audio_device});
        sound_panel = std::make_unique<viper::app::SoundPanel>(
            *cockpit_sound, *mixer, *audio_device,
            o.sound_tuning.empty() ? platform::config_dir() / "cockpit_sound.txt"
                                   : std::filesystem::path{o.sound_tuning});
        sound_panel->load();
        if (o.sound_bench) {
            sound_panel->open_bench();
        }
    }

    // The product UI (RmlUi, Plan F). Declared after the renderer: it goes first.
    std::unique_ptr<viper::ui::Ui> screens;
    std::unique_ptr<viper::app::Menu> menu;  // null: flying without
    const std::vector<viper::app::Departure> offered =
        viper::app::departures(start_of(o, environment.get()), o.bandit, environment.get());
    if (o.has_menus && renderer->ui_render_interface() != nullptr) {
        screens = std::make_unique<viper::ui::Ui>(window.sdl(), *renderer->ui_render_interface(),
                                                  o.data_dir);
    }
    if (screens && screens->ok()) {
        std::vector<viper::app::ScheduledFlight> schedule;
        schedule.reserve(offered.size());
        for (const viper::app::Departure& d : offered) {
            schedule.push_back(d.line);
        }
        menu = std::make_unique<viper::app::Menu>(
            *screens->context(), o.data_dir, std::move(schedule), theatre_dir,
            start_of(o, environment.get()), platform::config_dir() / "plans");
    }
    if (menu && !menu->ok()) {
        menu.reset();
    }
    if (o.main_menu && !menu) {
        VIPER_LOG_ERROR("ui", "there is no main menu; viper --fly flies without it");
        return 1;
    }

    // The sim thread; its body is set below and it starts right before the
    // main loop. Everything the body touches is guarded by its mutex.
    std::function<void(const platform::SimThread::Wake&)> sim_body;
    platform::SimThread sim_thread{[&](const platform::SimThread::Wake& w) { sim_body(w); }};
    platform::FixedStepClock& clock = sim_thread.clock();  // only with the mutex held
    // What each tick publishes (presentation, DR-02): every entity plus the
    // player's own data. Written by the sim thread, sampled by the main
    // thread, both with the mutex held.
    sim::PresentationBuffer<sim::Published<testbed::PlayerView>> player;
    sim::PresentationBuffer<sim::Published<flight::JetView>> jet;
    // The newest tick whose events the render side has handled (guarded by the
    // mutex like the buffers).
    sim::Tick events_seen = 0;
    // The last refusal the render side logged (render thread only): log the
    // refusal when it changes to non-zero.
    std::uint8_t last_refusal = 0;
    // After every start: the views and the controls forget the flight before.
    const auto forget_last_flight = [&] {
        if (game) {
            combat->clear_events();
            jet.reset(world.tick(), combat->published(world));
            events_seen = world.tick();
            mapper->place_axes(jet.current().player.axes);
            emitter->resend_all();
        } else {
            player.reset(world.tick(), {testbed::entities(world), testbed::player_view(world), {}});
        }
    };
    forget_last_flight();
    if (o.paused) {
        clock.set_paused(true);  // the sim thread has not started yet
    }
    bool quit = false;
    bool mouse_look = false;
    bool shot_requested = false;
    bool ded_steerpoint = false;  // the DED's page about the steerpoint is on
    // While a menu is open, the sim stands still and no control reaches the jet. With the mutex
    // held.
    const auto menu_open = [&] { return menu && menu->screen() != Screen::None; };
    render::Scene scene;
    if (game) {
        scene.fires = viper::app::light_fires(o.fires, game->environment());
        const auto outside = std::ranges::count_if(o.fires, [&](const viper::app::FirePlace& p) {
            return environment &&
                   !environment->ground(sim::degrees(p.latitude), sim::degrees(p.longitude))
                        .in_theatre();
        });
        if (outside > 0) {
            VIPER_LOG_WARN("app",
                           "{} of {} fires are outside of the theatre: they burn at sea level, "
                           "under the ground that is drawn there",
                           outside, o.fires.size());
        }
    } else if (!o.fires.empty()) {
        VIPER_LOG_WARN("app", "--fires: only in the flight world");
    }
    double next_pass_log = 5.0;
    // Peak GPU time per pass between log lines: passes that only run on
    // some frames (terrain upload, terrain shadows) are rarely in the
    // sampled frame.
    bool memory_low = false;
    std::map<std::string, double> pass_peak_ms;
    std::uint32_t screenshots_taken = 0;
    std::filesystem::path shot_wanted;  // of the next frame

    sim::Console console{world};

    // weapons.reload: load data/weapons again and compare it with the running
    // world's library. Nothing is swapped into the world (see weapons_reload).
    console.add_command(
        "weapons.reload", "weapons.reload: load data/weapons again and compare it with the world's",
        [&](std::span<const std::string_view>, sim::Console::Output& out) {
            session::weapons_reload(o.data_dir, combat ? &combat->library : nullptr, out);
        });
    if (combat) {
        combat->add_console_commands(console, world);
    }
    console.add_command("pause", "pause the sim clock", [&](auto, sim::Console::Output& out) {
        clock.set_paused(true);
        out.emplace_back("paused");
    });
    console.add_command("resume", "resume the sim clock", [&](auto, sim::Console::Output& out) {
        if (menu_open()) {
            out.emplace_back("a menu is open");
            return;
        }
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

    // What the renderer shows; changed from the console and the mouse.
    render::RenderSettings settings = render_settings(o, headset);
    bool mirror = o.mirror;               // console: render mirror on (a second view)
    render::clouds::Weather sky = o.sky;  // the one wanted; changed from the console and F5
    viper::app::ViewControl view;
    viper::app::ChaseCamera chase;
    std::optional<viper::app::ChaseCamera::Step> chase_step;  // V was pressed
    std::optional<double> crashed_since;                      // s since the start of the app
    bool crash_menu_shown = false;
    if (cockpit_eye) {
        view.design_eye = *cockpit_eye;
    }
    const auto look_as = [&view](const Options& v) {
        view.vfov_deg = view.default_vfov_deg = v.fov;
        view.head.yaw_deg = v.look[0];
        view.head.pitch_deg = v.look[1];
        view.free = v.view;
    };
    look_as(o);
    const auto leave_chase = [&] {
        if (chase.on()) {
            chase.stop();
            view.free.reset();
        }
    };
    const auto above_ground = [&](viper::app::FreeCamera c) {
        if (environment) {
            constexpr double kAbove = 6.0;  // ft
            const double ground =
                environment->elevation_msl(sim::degrees(c.lat_deg), sim::degrees(c.lon_deg));
            c.alt_ft = std::max(c.alt_ft, sim::to_feet(sim::metres(ground)) + kAbove);
        }
        return c;
    };
    const auto centre_view = [&] {
        chase.home();
        view.centre();
    };

    // Between the menus and flying; all with the sim thread's mutex held.
    double covered_since = 0.0;
    // Drawn one after the other with nothing left to load. A single one says nothing: there is one
    // between two levels of detail, too.
    int frames_settled = 0;
    constexpr int kSettledFrames = 30;
    const auto stop_flying = [&] {
        clock.set_paused(true);
        mouse_look = false;
        SDL_SetWindowRelativeMouseMode(window.sdl(), false);
    };
    const auto go_on_flying = [&] {
        menu->close();
        emitter->resend_all();
        clock.set_paused(false);
    };
    const auto pause_flying = [&] {
        // Or a trigger that is let go in the menu stays pulled in the jet.
        std::vector<sim::Command> releases;
        emitter->release_held(frame, world.tick(), releases);
        for (const sim::Command& c : releases) {
            (void)world.submit(c);
        }
        stop_flying();
        const auto flown = static_cast<int>(sim::seconds(world.tick()));
        menu->show_pause(sim::utc_text(jet.current().player.sim_days).substr(11, 5),
                         std::format("{}:{:02}", flown / 60, flown % 60),
                         jet.current().player.crashed);
    };
    const viper::app::ScheduledFlight* flown = nullptr;  // null: none of the menu's
    std::optional<viper::app::Departure> planned;        // the last one of the planner
    const auto flies_the_plan = [&] { return planned && flown == &planned->line; };
    // After Flights::begin() and again().
    const auto after_start = [&](const sim::LoadResult& begun_now) {
        if (begun_now.ok) {
            forget_last_flight();
            leave_chase();
            view.centre();
        }
        if (!menu) {
            return;
        }
        stop_flying();
        if (begun_now.ok) {
            menu->show_cover(flown);
            covered_since = platform::seconds_since_start();
            frames_settled = 0;
        } else {
            VIPER_LOG_ERROR("app", "no start: {}", begun_now.error);
            if (flies_the_plan()) {
                menu->show_planner(begun_now.error);
            } else {
                menu->show_main(begun_now.error);
            }
        }
    };
    const auto choose = [&](viper::app::Menu::Choice choice) {
        using Choice = viper::app::Menu::Choice;
        switch (choice) {
            case Choice::None: break;
            case Choice::Fly: {
                const viper::app::Departure& flight = offered[menu->selected()];
                VIPER_LOG_INFO("app", "flight of the menu: {}, {}", flight.line.callsign,
                               flight.line.mission);
                flown = &flight.line;
                after_start(begin_flight(*flights, flight.start, o.data_dir, environment.get()));
                break;
            }
            case Choice::Resume: go_on_flying(); break;
            case Choice::Again: after_start(flights->again()); break;
            case Choice::End:
                flights->end();
                if (flies_the_plan()) {
                    menu->show_planner();
                } else {
                    menu->show_main();
                }
                break;
            case Choice::Controls: binding_screen->toggle(); break;
            case Choice::Exit: quit = true; break;
            case Choice::Map:
                menu->show_map(viper::app::waypoints(flying->fight.route(world)));
                break;
            case Choice::Plan: menu->show_planner(); break;
            case Choice::FlyPlan: {
                viper::app::Planner& planner = *menu->planner();
                planner.keep_as_last_flown();
                planned = viper::app::planned_flight(start_of(o, environment.get()), planner.plan(),
                                                     planner.in_the_air_at(), environment.get());
                VIPER_LOG_INFO("app", "planned flight: {}, {}", planned->line.mission,
                               planned->line.place);
                flown = &planned->line;
                after_start(begin_flight(*flights, planned->start, o.data_dir, environment.get()));
                break;
            }
            case Choice::Back: menu->go_back(); break;
        }
    };
    if (o.main_menu) {
        stop_flying();
        menu->show_main();
    }

    if (flights) {
        const auto report = [&](const sim::LoadResult& begun_now, sim::Console::Output& out) {
            if (!begun_now.ok) {
                out.push_back(std::format("cannot load: {}", begun_now.error));
                return;
            }
            after_start(begun_now);
            out.push_back(std::format("a new flight at tick {}, hash {:016x}", world.tick(),
                                      world.state_hash()));
        };
        console.add_command(
            "load", "load FILE: a new flight that begins with a snapshot",
            [&, report](std::span<const std::string_view> args, sim::Console::Output& out) {
                if (args.size() != 1) {
                    out.emplace_back("usage: load FILE");
                    return;
                }
                const sim::LoadResult loaded = load_flight(*flights, args[0]);
                if (loaded.ok) {
                    flown = nullptr;
                }
                report(loaded, out);
            });
        console.add_command(
            "restart", "restart: the last flight from its beginning",
            [&, report](auto, sim::Console::Output& out) { report(flights->again(), out); });
    }
    if (menu) {
        console.add_command(
            "ui", "ui reload: read the menus (data/ui) again",
            [&](std::span<const std::string_view> args, sim::Console::Output& out) {
                if (args.size() != 1 || args[0] != "reload") {
                    out.emplace_back("usage: ui reload");
                    return;
                }
                menu->reload();
                out.emplace_back(menu->ok()
                                     ? "read again"
                                     : "cannot be read, see the log; mend it and read again");
            });
    }
    std::unique_ptr<viper::app::OpenTrackReceiver> opentrack;
    if (o.opentrack) {
        opentrack = std::make_unique<viper::app::OpenTrackReceiver>(*o.opentrack);
        if (opentrack->ok()) {
            view.tracking = true;
            VIPER_LOG_INFO("app", "OpenTrack: listening on UDP port {}", *o.opentrack);
        } else {
            VIPER_LOG_WARN("app", "OpenTrack: cannot listen on UDP port {}", *o.opentrack);
        }
    }
    console.add_command(
        "render",
        "render NAME VALUE: ev100 (fixed exposure, 0 automatic), ev (compensation), relief, "
        "mie, hud, displays (cockpit display brightness), fov, scale, vr-sharp (how far out the "
        "headset's picture is as fine as it can be, 0.3 to 1), clouds on|off, "
        "sky NAME[,NUMBER=VALUE...] (as --clouds-weather; takes a second or two), "
        "cloud-quality film|reference|high|target|low, cloud-scale (0: the "
        "quality's) and cloud-steps (how often a ray looks at most, 0: the quality's), "
        "stress-min-pixels, stress-tree-far-pixels, stress-shadow-strength, "
        "stress-shadow-far-texels and "
        "stress-shadows|stress-shadow-trees|stress-shadow-freeze|"
        "stress-shadow-view-cull on|off (with --stress), fires on|off, "
        "terrain-lod-pixels, "
        "terrain-mesh-pixels, terrain-mesh fixed|adaptive|fine, msaa, view (no value: "
        "show all); render passes: the frame's "
        "passes; render mirror on|off: a rear-view mirror (a second view, 20 Hz)",
        [&](std::span<const std::string_view> args, sim::Console::Output& out) {
            struct Knob {
                std::string_view name;
                double* value;
                double lo, hi;
            };
            const std::array<Knob, 16> knobs{
                {{"ev100", &settings.fixed_ev100, -6.0, 20.0},
                 {"ev", &settings.exposure_compensation, -6.0, 6.0},
                 {"relief", &settings.relief, 0.0, 1.0},
                 {"mie", &settings.mie, 0.0, 20.0},
                 {"hud", &settings.hud_brightness, 0.0, 4.0},
                 {"displays", &settings.display_brightness, 0.0, 8.0},
                 {"fov", &view.vfov_deg, 10.0, 120.0},
                 {"scale", &settings.render_scale, 0.25, 2.0},
                 {"vr-sharp", &settings.sharp_to, 0.3, 1.0},
                 {"cloud-keep", &settings.clouds_keep, 0.0, 0.98},
                 {"terrain-lod-pixels", &settings.terrain_lod_pixels, 1.0, 16.0},
                 {"stress-min-pixels", &settings.stress_min_pixels, 0.0, 50.0},
                 {"stress-tree-far-pixels", &settings.stress_tree_far_pixels, 0.0, 200.0},
                 {"stress-shadow-strength", &settings.stress_shadow_strength, 0.0, 1.0},
                 {"stress-shadow-far-texels", &settings.stress_shadow_far_texels, 1.0, 8.0},
                 {"terrain-mesh-pixels", &settings.terrain_mesh_pixels, 0.25, 8.0}}};
            struct Switch {
                std::string_view name;
                bool* value;
            };
            const std::array<Switch, 8> switches{
                {{"clouds", &settings.clouds_on},
                 {"fires", &settings.fires_on},
                 {"cloud-far-view", &settings.clouds_far_view},
                 {"count-triangles", &settings.count_triangles},
                 {"stress-shadows", &settings.stress_shadows},
                 {"stress-shadow-trees", &settings.stress_shadow_trees},
                 {"stress-shadow-freeze", &settings.stress_shadow_freeze},
                 {"stress-shadow-view-cull", &settings.stress_shadow_view_cull}}};
            const auto cloud_steps = [&settings] {
                return std::format("cloud-steps {}",
                                   render::clouds::effective_steps(settings.clouds_steps,
                                                                   settings.clouds_quality));
            };
            const auto cloud_scale = [&settings] {
                return std::format("cloud-scale {}",
                                   render::clouds::effective_scale(settings.clouds_march_scale,
                                                                   settings.clouds_quality));
            };
            if (args.empty()) {
                for (const Knob& k : knobs) {
                    out.push_back(std::format("{} {}", k.name, *k.value));
                }
                for (const Switch& s : switches) {
                    out.push_back(std::format("{} {}", s.name, *s.value ? "on" : "off"));
                }
                out.push_back(std::format("sky {}", render::clouds::weather_text(sky)));
                out.push_back(cloud_scale());
                out.push_back(cloud_steps());
                out.push_back(std::format("cloud-quality {}",
                                          render::clouds::quality_name(settings.clouds_quality)));
                out.push_back(std::format("msaa {}", settings.msaa));
                out.push_back(std::format("terrain-mesh {}",
                                          render::terrain_mesh_name(settings.terrain_mesh)));
                out.push_back(std::format("view {}", render::debug_view_name(settings.debug_view)));
                return;
            }
            if (args.size() == 2 && args[0] == "view") {
                if (const auto v = render::parse_debug_view(args[1])) {
                    settings.debug_view = *v;
                    out.push_back(std::format("view {}", args[1]));
                    return;
                }
            }
            if (args.size() == 2 && args[0] == "mirror" && (args[1] == "on" || args[1] == "off")) {
                mirror = args[1] == "on";
                out.push_back(std::format("mirror {}", args[1]));
                return;
            }
            if (args.size() == 2 && args[0] == "terrain-mesh") {
                if (const auto mesh = render::parse_terrain_mesh(args[1])) {
                    settings.terrain_mesh = *mesh;
                    out.push_back(std::format("terrain-mesh {}", args[1]));
                    return;
                }
            }
            for (const Switch& s : switches) {
                if (args.size() == 2 && args[0] == s.name &&
                    (args[1] == "on" || args[1] == "off")) {
                    *s.value = args[1] == "on";
                    out.push_back(std::format("{} {}", s.name, args[1]));
                    return;
                }
            }
            if (args.size() == 1 && args[0] == "passes") {
                for (const std::string& line : renderer->pass_list()) {
                    out.push_back(line);
                }
                return;
            }
            std::uint32_t n = 0;
            if (args.size() == 2 && args[0] == "msaa" && parse_number(args[1], n) &&
                (n == 1 || n == 2 || n == 4 || n == 8)) {
                settings.msaa = n;
                out.push_back(std::format("msaa {}", n));
                return;
            }
            if (args.size() == 2 && args[0] == "cloud-steps" && parse_number(args[1], n) &&
                (n == 0 || (n >= 4 && n <= render::clouds::kMostSteps))) {
                settings.clouds_steps = n;
                out.push_back(cloud_steps());
                return;
            }
            if (args.size() == 2 && args[0] == "sky") {
                if (const auto wanted = render::clouds::parse_weather(args[1])) {
                    sky = *wanted;
                    settings.clouds_on = true;
                    out.push_back(std::format("sky {}", render::clouds::weather_text(sky)));
                    return;
                }
            }
            if (args.size() == 2 && args[0] == "cloud-quality") {
                if (const auto quality = render::clouds::parse_quality(args[1])) {
                    settings.clouds_quality = *quality;
                    settings.clouds_tuned.reset();
                    out.push_back(std::format("cloud-quality {}", args[1]));
                    return;
                }
            }
            double x = 0.0;
            if (args.size() == 2 && args[0] == "cloud-scale" && sim::parse_double(args[1], x) &&
                (x == 0.0 || (x >= 0.25 && x <= 1.0))) {
                settings.clouds_march_scale = x;
                out.push_back(cloud_scale());
                return;
            }
            for (const Knob& k : knobs) {
                if (args.size() == 2 && args[0] == k.name && sim::parse_double(args[1], x) &&
                    x >= k.lo && x <= k.hi) {
                    *k.value = x;
                    out.push_back(std::format("{} {}", k.name, x));
                    return;
                }
            }
            out.emplace_back(
                "usage: render "
                "ev100|ev|relief|mie|hud|displays|fov|scale|vr-sharp|terrain-lod-pixels|"
                "cloud-keep|cloud-scale|cloud-steps|"
                "stress-min-pixels|stress-tree-far-pixels|stress-shadow-strength|"
                "stress-shadow-far-texels|"
                "terrain-mesh-pixels VALUE, "
                "render sky NAME[,NUMBER=VALUE...], "
                "render cloud-quality film|reference|high|target|low, "
                "render "
                "clouds|cloud-far-view|stress-shadows|stress-shadow-trees|stress-shadow-freeze|"
                "stress-shadow-view-cull on|off, "
                "render terrain-mesh fixed|adaptive|fine, "
                "render msaa 1|2|4|8, "
                "render view final|depth|velocity|luminance|photos, render passes, "
                "render mirror on|off");
        });
    console.add_command(
        "time", "time YYYY-MM-DDTHH:MM or HH:MM: set the sim date and time (UTC), for the sun",
        [&](std::span<const std::string_view> args, sim::Console::Output& out) {
            if (!game) {
                out.emplace_back("no clock in the testbed world");
                return;
            }
            // The sim date now; the command changes the clock's epoch so that
            // the date at the tick it applies on is the wanted one. It is a sim command:
            // recorded, and a replay shows the same sky.
            const double now = game->view(world).sim_days;
            std::optional<double> want;
            if (args.size() == 1 && args[0].size() == 5) {
                // Keep the date, change the time of day.
                if (const auto d = viper::app::parse_utc(std::format("2026-10-15T{}", args[0]))) {
                    want = std::floor(now - 0.5) + 0.5 + (*d - (std::floor(*d - 0.5) + 0.5));
                }
            } else if (args.size() == 1) {
                want = viper::app::parse_utc(args[0]);
            }
            if (!want) {
                out.emplace_back("usage: time HH:MM or time YYYY-MM-DDTHH:MM (UTC)");
                return;
            }
            const double epoch = *want - viper::world::sim_days(0.0, world.tick());
            if (world.submit({.tick = world.tick(),
                              .type = viper::world::command::kSetEpoch,
                              .target = 0,
                              .value = epoch})) {
                out.push_back(std::format("time {} UTC", args[0]));
            } else {
                out.emplace_back("cannot set the time now");
            }
        });

    render::DebugUi ui{console, session.ring()};
    if (o.main_menu) {
        ui.toggle_overlay();  // off: numbers for developers, F3 shows them
    }
    viper::app::PerformancePanel performance_panel{settings};
    viper::app::SeatPanel seat_panel{view.seat, platform::config_dir() / "seat.txt"};
    platform::RunProfiler profiler{5.0};
    OverlayStats stats;
    LatencyStats latency;
    double throttle = 0.0;  // the testbed player starts at idle
    std::size_t next_test_step = 0;
    const double start_s = platform::seconds_since_start();
    const sim::Tick first_tick = world.tick();
    std::string test_failure;  // what the self-test found
    bool menu_was_in_front = false;
    std::optional<viper::app::MenuTour> tour;
    if (o.self_test && menu) {
        tour.emplace();
    }
    std::uint64_t frames = 0;

    // --stress: after the theatre and the renderer, before the bench states the scene.
    std::optional<viper::bench::StressInfo> stress_info;
    if (!o.stress.empty()) {
        viper::app::StressLoad loaded =
            viper::app::load_stress_scene(*renderer, environment.get(), o.stress, o.stress_verify);
        if (!loaded.ok) {
            return loaded.exit_code;
        }
        stress_info = std::move(loaded.info);
    }

    // The weather's sky is made once it is known where and when the eye is.
    std::optional<viper::app::WeatherSky> weather_sky;
    struct Seen {
        sim::Vec3 eye;
        double days = 0.0;
    };
    std::optional<Seen> last_seen;
    // --clouds: before the first frame.
    if (o.clouds && sky.name != render::clouds::kOfTheTheatre.name && !renderer->set_sky(sky)) {
        VIPER_LOG_ERROR("render", "clouds: cannot set up the sky");
        return 5;
    }

    double utc_days = o.utc_days;  // shown, where the sim has no date of its own
    const auto bench_info = [&] {
        viper::bench::RunInfo info;
        info.commit = o.bench_commit;
        info.gpu = device.device_name();
        info.driver =
            viper::bench::driver_version_text(device.vendor_id(), device.driver_version());
        info.theatre = o.bench_theatre;
        info.camera = o.bench_cam;
        info.sweep_to = o.bench_sweep_cam;
        info.views = o.two_eyes ? 2 : 1;
        info.cameras_confirmed = o.bench_cameras_confirmed;
        info.width = renderer->width();
        info.height = renderer->height();
        info.utc_days = utc_days;
        info.validation = o.vulkan.validation;
        info.stress = stress_info;
        if (xr_session) {
            const VkExtent2D e = xr_session->eye_extent();
            info.width = e.width;
            info.height = e.height;
            info.views = 2;
            const viper::xr::HiddenMesh& mesh = xr_session->hidden_mesh();
            info.vr = viper::bench::VrInfo{
                .target_hz = o.bench_hz,
                .eye_mask = !o.no_eye_mask && !(mesh.eyes[0].empty() && mesh.eyes[1].empty())};
        }
        return info;
    };
    std::optional<viper::app::BenchRun> bench;  // --bench, or one of --views
    if (o.bench_frames > 0) {
        viper::bench::RunPlan plan;
        plan.sample_frames = o.bench_frames;
        bench.emplace(bench_info(), plan, o.bench_out, o.bench_series);
    }
    std::size_t next_view = 0;
    bool view_shot = false;  // the picture of the present view is asked for
    bool view_failed = false;
    const std::filesystem::path views_dir = o.views_out;
    if (!views->empty()) {
        std::error_code ec;
        std::filesystem::create_directories(views_dir, ec);
        std::filesystem::remove(views_dir / "rows.jsonl", ec);
    }
    const auto show_view = [&](const NamedView& v) {
        settings = render_settings(v.options, headset);
        settings.exposure_at_once = true;
        sky = v.options.sky;
        utc_days = v.options.utc_days;
        look_as(v.options);
        viper::bench::RunInfo info = bench_info();
        info.camera = {.name = v.name};
        if (view.free) {
            info.camera = {v.name, view.free->lat_deg, view.free->lon_deg, view.free->alt_ft,
                           view.free->heading_deg};
        }
        // Until the pixels of far clouds that are kept from frame to frame are all of this view.
        constexpr viper::bench::RunPlan kPlan{.warmup_frames = 90, .sample_frames = 60};
        bench.emplace(std::move(info), kPlan, views_dir / "rows.jsonl", "");
        view_shot = false;
    };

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
        mapper->update(dt, devices->read_keyboard(), frame);
        for (const input::ActionEdge& e : frame.edges) {
            if (!e.pressed) {
                continue;
            }
            switch (e.action) {
                case flight::action::kPause:
                    if (!menu_open()) {
                        clock.set_paused(!clock.paused());
                        VIPER_LOG_INFO("app", "{}", clock.paused() ? "paused" : "running");
                    }
                    break;
                case flight::action::kConsole:
                case flight::action::kMarkLog:
                case flight::action::kViewCentre:
                case flight::action::kDedSteerpoint:
                case flight::action::kViewChase:
                case flight::action::kBindingScreen: local_actions.push_back(e.action); break;
                default: break;
            }
        }
        if (menu_open()) {
            (void)devices->take_oldest_event_ns();  // nothing waits for it
            return 0;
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
                // Entities with the munitions, and the tick's events drained
                // once (the session clears them on a load).
                jet.publish(world.tick(), combat->published(world));
                const flight::JetView& v = jet.current().player;
                if (cockpit_sound) {
                    cockpit_sound->submit(viper::sound::cockpit_input(v));
                }
                flights->sample(v);
            } else {
                player.publish(world.tick(),
                               {testbed::entities(world), testbed::player_view(world), {}});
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

    viper::app::FrameRecords frame_records;
    viper::app::FlightRecording recording{session.log_path().parent_path() /
                                          (session.log_path().stem().string() + "-frames.jsonl")};
    std::uint32_t periods_missed = 0;  // LateFrames::missed_periods, up to the last frame
    viper::bench::LateFrameLog vr_late{render::kFramesInFlight};
    int marks = 0;
    const auto mark_log = [&] {
        VIPER_LOG_WARN("app", "MARK {} by the user; ms of the latest frames:{}", ++marks,
                       vr_late.recent());
        recording.keep();
    };
    const auto vr_mark = [&](viper::bench::VrStage stage) {
        vr_late.mark(stage, platform::monotonic_ns());
    };
    sim::LeadFilter display_lead;  // VR: how far ahead the headset shows a frame
    // VR bench runs freeze the head on the first frame's eyes: terrain
    // selection follows the head, so a live head keeps the wanted set
    // changing and the bench never settles (only parent nodes are drawn).
    // Levelled, so that a row does not depend on how the headset lies.
    std::optional<std::array<viper::xr::EyeView, 2>> bench_eyes;
    std::uint64_t vr_samples = 0;
    sim_thread.start();
    bool renderer_failed = false;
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
            const bool escape = ev.type == SDL_EVENT_KEY_DOWN && !ev.key.repeat &&
                                ev.key.key == SDLK_ESCAPE && !ui.console_open();
            if (escape && binding_screen && binding_screen->open()) {
                binding_screen->toggle();
                continue;
            }
            if (escape && menu && !menu_open()) {
                pause_flying();
                continue;
            }
            // Dear ImGui is in front of the menus, and the menus in front of the jet.
            const bool ui_wants = renderer->handle_event(ev);
            const bool in_menu = menu_open();
            // A key that is held chooses once: it may already be on another screen. In a field it
            // repeats. Alt+Enter is for the window. Where the mouse is, the menus always hear, for
            // when one opens.
            const bool chooses =
                ev.type != SDL_EVENT_KEY_DOWN ||
                ((!ev.key.repeat || (menu && menu->typing())) && (ev.key.mod & SDL_KMOD_ALT) == 0);
            if (screens && (ev.type == SDL_EVENT_MOUSE_MOTION ||
                            (in_menu && !ui_wants && !ui.console_open() && chooses))) {
                screens->handle_event(ev);
            }
            if (devices) {
                // Keys go to the UI while it has keyboard focus; the jet's side of the joysticks
                // is in sample_input().
                devices->handle_event(ev, ui_wants || ui.console_open() || in_menu);
            }
            switch (ev.type) {
                case SDL_EVENT_QUIT:
                case SDL_EVENT_WINDOW_CLOSE_REQUESTED: quit = true; break;
                case SDL_EVENT_WINDOW_PIXEL_SIZE_CHANGED:
                case SDL_EVENT_WINDOW_RESTORED:
                case SDL_EVENT_WINDOW_ENTER_FULLSCREEN:
                case SDL_EVENT_WINDOW_LEAVE_FULLSCREEN: renderer->request_resize(); break;
                case SDL_EVENT_MOUSE_BUTTON_DOWN:
                case SDL_EVENT_MOUSE_BUTTON_UP:
                    if (ev.button.button == SDL_BUTTON_RIGHT) {
                        mouse_look =
                            ev.type == SDL_EVENT_MOUSE_BUTTON_DOWN && !ui_wants && !in_menu;
                        SDL_SetWindowRelativeMouseMode(window.sdl(), mouse_look);
                    }
                    break;
                case SDL_EVENT_MOUSE_MOTION:
                    if (mouse_look && model_viewer) {
                        model_viewer->orbit(static_cast<double>(ev.motion.xrel),
                                            static_cast<double>(ev.motion.yrel));
                    } else if (mouse_look && chase.on()) {
                        chase.orbit(static_cast<double>(ev.motion.xrel),
                                    static_cast<double>(ev.motion.yrel));
                    } else if (mouse_look) {
                        view.look(static_cast<double>(ev.motion.xrel),
                                  static_cast<double>(ev.motion.yrel));
                    }
                    break;
                case SDL_EVENT_MOUSE_WHEEL:
                    if (!ui_wants && model_viewer) {
                        model_viewer->zoom(static_cast<double>(ev.wheel.y));
                    } else if (!ui_wants && !in_menu && chase.on()) {
                        chase.zoom(static_cast<double>(ev.wheel.y));
                    } else if (!ui_wants && !in_menu) {
                        view.zoom(static_cast<double>(ev.wheel.y));
                    }
                    break;
                case SDL_EVENT_KEY_DOWN: {
                    const bool alt = (ev.key.mod & SDL_KMOD_ALT) != 0;
                    if (ev.key.key == SDLK_F11 || (alt && ev.key.key == SDLK_RETURN)) {
                        if (!ev.key.repeat) {
                            window.toggle_fullscreen();
                        }
                    } else if (!ui_wants && !ev.key.repeat && ev.key.key == SDLK_F3) {
                        ui.toggle_overlay();
                    } else if (!ui_wants && !ev.key.repeat && ev.key.key == SDLK_F4) {
                        if (sound_panel) {
                            sound_panel->toggle();
                        }
                    } else if (!ui_wants && !ev.key.repeat && ev.key.key == SDLK_F5) {
                        performance_panel.toggle();
                    } else if (!ui_wants && !ev.key.repeat && ev.key.key == SDLK_F6) {
                        seat_panel.toggle();
                    } else if (!ui_wants && !ev.key.repeat && ev.key.key == SDLK_F10) {
                        mark_log();
                    } else if (!ui_wants && !ev.key.repeat && ev.key.key == SDLK_F12) {
                        const std::filesystem::path shot =
                            session.log_path().parent_path() /
                            std::format("{}-{}.png", session.log_path().stem().string(),
                                        ++screenshots_taken);
                        shot_wanted = shot;
                        recording.keep();
                    } else if (!ui_wants && !ev.key.repeat && ev.key.key == SDLK_KP_5) {
                        centre_view();
                    } else if (ui_wants || game) {
                        break;  // the flight world's keys come from the bindings
                    } else if (model_viewer) {
                        const bool shift = (ev.key.mod & SDL_KMOD_SHIFT) != 0;
                        const double step = shift ? 10.0 : 1.0;
                        switch (ev.key.key) {
                            case SDLK_TAB: model_viewer->select(shift ? -1 : 1); break;
                            case SDLK_LEFT:
                            case SDLK_MINUS: model_viewer->nudge(-step); break;
                            case SDLK_RIGHT:
                            case SDLK_EQUALS: model_viewer->nudge(step); break;
                            case SDLK_0: model_viewer->reset_poses(); break;
                            case SDLK_HOME: model_viewer->home(); break;
                            default: break;
                        }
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
                } else if (action == flight::action::kMarkLog) {
                    mark_log();
                } else if (action == flight::action::kViewCentre) {
                    centre_view();
                } else if (action == flight::action::kViewChase) {
                    using Step = viper::app::ChaseCamera::Step;
                    const bool shift = (SDL_GetModState() & SDL_KMOD_SHIFT) != 0;
                    chase_step = shift ? Step::Previous : Step::Next;
                } else if (action == flight::action::kDedSteerpoint) {
                    ded_steerpoint = !ded_steerpoint;
                }
            }
            local_actions.clear();
        }
        if (menu) {
            choose(menu->take_choice());
            if (menu->screen() == Screen::Map || menu->screen() == Screen::Planner) {
                const std::optional<viper::map::Position> at = menu->under_mouse();
                menu->show_position(at, at ? environment->elevation_msl(sim::degrees(at->lat_deg),
                                                                        sim::degrees(at->lon_deg))
                                           : 0.0);
            }
            menu->set_hidden(binding_screen->open());
            menu->update();
            // When a menu comes to the front the keys are its own, not those of an open panel.
            const bool in_front = menu_open() && !binding_screen->open() && !ui.console_open();
            if (in_front && !menu_was_in_front) {
                ImGui::SetWindowFocus(nullptr);
            }
            menu_was_in_front = in_front;
        }
        const double now_s = platform::seconds_since_start();
        constexpr double kLook = 5.0;  // at the wreck, before the menu comes
        if (!game || !jet.current().player.crashed) {
            crashed_since.reset();
            crash_menu_shown = false;
        } else if (!crashed_since) {
            crashed_since = now_s;
            if (chase.on() || !view.free) {
                view.centre();
                chase.watch(jet.current().player.id.value);
            }
        } else if (menu && !menu_open() && !crash_menu_shown && now_s - *crashed_since > kLook) {
            crash_menu_shown = true;
            pause_flying();
        }
        if (tour) {
            tour->step(window.sdl(), menu->screen(), now_s, frames);
            quit = quit || tour->stuck();
        } else if (o.self_test && next_test_step < std::size(kSelfTest) &&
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
                    if (flights) {
                        for (const std::string& line : console.execute("restart")) {
                            VIPER_LOG_INFO("selftest", "restart: {}", line);
                        }
                        if (world.tick() != first_tick) {
                            test_failure = "the flight did not begin again";
                        }
                    }
                    (void)console.execute(game ? "set flight.pitch_trim_rate 0.6"
                                               : "set testbed.climb_gain 0.03");
                    // Scene pipelines rebuilt while frames are in flight
                    // (deferred destruction), a velocity target and the
                    // depth resolve (debug view), and the pass list.
                    (void)console.execute("render msaa 2");
                    (void)console.execute("render view velocity");
                    (void)console.execute("render mirror on");
                    for (const std::string& line : console.execute("render passes")) {
                        VIPER_LOG_INFO("selftest", "pass {}", line);
                    }
                    break;
                case TestStep::Bindings:
                    if (binding_screen) {
                        binding_screen->toggle();
                    }
                    if (sound_panel) {
                        sound_panel->open_bench();  // drawn until the end of the test
                    }
                    (void)console.execute(std::format("render msaa {}", o.msaa));
                    (void)console.execute("render view depth");
                    (void)console.execute("render mirror off");
                    break;
                case TestStep::Quit: quit = true; break;
            }
        }
        if (o.seconds && now_s - start_s >= *o.seconds) {
            quit = true;
        }

        // Head: keypad slew (held keys), OpenTrack.
        const double frame_dt = std::min(stats.frame_ms > 0.0 ? stats.frame_ms * 1e-3 : 0.016, 0.1);
        if (!ui.console_open()) {
            const bool* keys = SDL_GetKeyboardState(nullptr);
            const double sx =
                (keys[SDL_SCANCODE_KP_6] ? 1.0 : 0.0) - (keys[SDL_SCANCODE_KP_4] ? 1.0 : 0.0);
            const double sy =
                (keys[SDL_SCANCODE_KP_8] ? 1.0 : 0.0) - (keys[SDL_SCANCODE_KP_2] ? 1.0 : 0.0);
            if ((sx != 0.0 || sy != 0.0) && !chase.on()) {
                view.slew(sx, sy, frame_dt);
            }
        }
        if (opentrack) {
            (void)opentrack->poll(view.track);
        }

        // --screenshot: once the terrain has loaded (or the time is up), take
        // the shot, then quit once it is written.
        if (!o.screenshot.empty()) {
            const double t = now_s - start_s;
            if (!shot_requested && t >= o.screenshot_after &&
                (renderer->terrain_idle() || t >= 3.0 * o.screenshot_after + 2.0)) {
                shot_wanted = o.screenshot;
                if (mirror) {
                    std::filesystem::path m = o.screenshot;
                    m.replace_filename(m.stem().string() + "-mirror" + m.extension().string());
                    renderer->request_view_screenshot("mirror", m);
                }
                shot_requested = true;
                VIPER_LOG_INFO("app", "screenshot {} at {:.1f} s (terrain {}, EV {:.1f})",
                               o.screenshot, t,
                               renderer->terrain_idle() ? "loaded" : "still loading",
                               renderer->exposure().ev100);
            } else if (shot_requested && shot_wanted.empty() && !renderer->screenshot_pending()) {
                quit = true;
            }
        }

        lock.unlock();

        // VR: the headset paces the loop (xrWaitFrame blocks until it is time
        // to draw the next frame) and gives the eye poses for when the frame
        // will be shown.
        std::optional<viper::xr::Frame> xr_frame;
        if (xr_session) {
            xr_session->poll();
            if (const viper::xr::HiddenMesh& mesh = xr_session->hidden_mesh();
                !o.no_eye_mask && mesh.revision != eye_mask_revision) {
                eye_mask_revision = mesh.revision;
                set_eye_mask(*renderer, mesh);
            }
            if (xr_session->exit_requested()) {
                quit = true;
            } else if (xr_session->running()) {
                vr_mark(viper::bench::VrStage::Other);
                xr_frame = xr_session->wait_frame();
                vr_mark(viper::bench::VrStage::Wait);
            }
        }
        const bool vr_draw =
            xr_frame && xr_frame->began && xr_frame->should_render && xr_frame->poses_valid;

        if (!bench && !views->empty()) {
            if (next_view < views->size()) {
                show_view((*views)[next_view++]);
            } else if (!renderer->screenshot_pending()) {
                quit = true;
            }
        }
        // Another sky, or the first; or that of the weather, which goes on.
        if (settings.clouds_on && sky.name == render::clouds::kOfTheTheatre.name) {
            if (last_seen && !weather_sky) {
                const sim::geo::Geodetic at = sim::geo::to_geodetic(last_seen->eye);
                try {
                    const std::filesystem::path folder =
                        std::filesystem::path{o.data_dir} / "climate";
                    const double latitude = sim::to_degrees(at.latitude);
                    const double longitude = sim::to_degrees(at.longitude);
                    const bool other = !o.weather_climate.empty();
                    const viper::world::Climate here =
                        viper::app::climate_near(folder, latitude, longitude);
                    const viper::world::Climate climate =
                        other ? viper::world::Climate::load(folder / (o.weather_climate + ".csv"))
                              : here;
                    std::array<double, 2> away{};
                    if (other) {
                        away = {climate.latitude - latitude, climate.longitude - longitude};
                    }
                    weather_sky.emplace(
                        viper::world::WeatherModel{climate, o.weather_seed, o.weather_lively}, away,
                        here.elevation - climate.elevation);
                } catch (const std::exception& e) {
                    VIPER_LOG_ERROR("app", "no weather: {}", e.what());
                    settings.clouds_on = false;
                }
            }
            if (weather_sky && !weather_sky->update(*renderer, last_seen->eye, last_seen->days)) {
                settings.clouds_on = false;  // logged
            }
        } else if (settings.clouds_on && (renderer->sky() == nullptr || *renderer->sky() != sky) &&
                   !renderer->set_sky(sky)) {
            settings.clouds_on = false;  // logged
        }

        // Render. Under the lock only the published sim state is sampled
        // and the overlay's numbers copied; the scene and the overlay are
        // built after it. On a monitor the state is interpolated between the
        // last two ticks; in VR it is sampled at the headset's predicted
        // display time less a smoothed lead, so the sim time shown steps with
        // the display. The debug UI takes the lock again (console commands
        // and the binding screen touch the sim).
        if (renderer->begin_frame(xr_frame.has_value())) {
            vr_mark(viper::bench::VrStage::Fence);
            lock.lock();
            const std::uint64_t now_ns = platform::monotonic_ns();
            sim::Published<flight::JetView> jet_now;
            const std::optional<viper::avionics::Destination> destination =
                game ? flying->fight.destination(world) : std::nullopt;
            const std::vector<std::string> radio =
                game ? viper::app::radio_lines(world) : std::vector<std::string>{};
            sim::Published<testbed::PlayerView> player_now;
            if (vr_draw && xr_frame->display_monotonic_ns != 0) {
                const double lead_ns =
                    display_lead.update(static_cast<double>(xr_frame->display_monotonic_ns) -
                                            static_cast<double>(now_ns),
                                        static_cast<double>(vr_late.late().period_ns()));
                if (vr_samples++ % 1000 == 0) {
                    VIPER_LOG_INFO("xr", "display {:.2f} ms ahead (smoothed) at frame {}",
                                   lead_ns * 1e-6, frames);
                }
                const double lead_ticks = clock.paused() ? 0.0
                                                         : lead_ns * clock.time_scale() /
                                                               static_cast<double>(clock.tick_ns());
                const double past_newest =
                    sim_thread.ticks_after(xr_frame->display_monotonic_ns) - lead_ticks;
                if (game) {
                    jet_now =
                        jet.sample(static_cast<double>(jet.newest_tick()) - 1.0 + past_newest);
                } else {
                    player_now = player.sample(static_cast<double>(player.newest_tick()) - 1.0 +
                                               past_newest);
                }
            } else {
                const double alpha = sim_thread.alpha(now_ns);
                if (game) {
                    jet_now = jet.interpolated(alpha);
                } else {
                    player_now = player.interpolated(alpha);
                }
            }
            if (game) {
                // The tick events, once each, whatever the frame rate. Nothing
                // draws or sounds them yet (a renderer plan's work): the log
                // shows the stream and the gap check is in place for the first
                // consumer.
                if (jet.events_lost(events_seen)) {
                    VIPER_LOG_WARN("app", "presentation events lost: {} ticks since the last frame",
                                   jet.newest_tick() - events_seen);
                }
                for (const sim::PresentationEvent& e : jet.events_since(events_seen)) {
                    VIPER_LOG_DEBUG("app", "event {} at tick {}: entity {}",
                                    static_cast<int>(e.kind), e.tick, e.entity);
                }
                events_seen = jet.newest_tick();
                // The release refusal, once each: the console answers
                // "pressed"; the reason lives here. (W06: with the shipped
                // data every release is refused until a weapon is mapped.)
                const std::uint8_t refusal = jet_now.player.refusal;
                if (refusal != 0 && refusal != last_refusal) {
                    VIPER_LOG_INFO("app", "release refused: {}", flight::refusal_name(refusal));
                }
                last_refusal = refusal;
                scene.fires.resize(o.fires.size());
                for (const sim::Vec3& wreck : flight::Flight::wrecks(world)) {
                    scene.fires.push_back(viper::app::fire_at_wreck(wreck, game->environment()));
                }
                viper::app::blow_on(scene.fires, game->environment());
            }
            const sim::Tick tick = world.tick();
            const bool paused = clock.paused();
            if (mixer) {
                mixer->set_active(!paused);  // the sound fades out while paused
            }
            const double time_scale = clock.time_scale();
            const OverlayStats shown = stats;
            const LatencyStats lat = latency;
            const std::size_t device_count = devices ? devices->devices().size() : 0;
            const std::size_t alive = world.ecs().alive_count();
            lock.unlock();

            std::vector<std::pair<std::string, std::string>> overlay{
                {"sim", std::format("tick {}  t {:.2f} s{}", tick, sim::seconds(tick),
                                    paused              ? "  PAUSED"
                                    : time_scale != 1.0 ? std::format("  x{}", time_scale)
                                                        : std::string{})},
                {"tick rate", std::format("{:.1f} /s", shown.ticks_per_s)},
                {"tick", std::format("{:.3f} ms (peak {:.3f})", shown.tick_ms, shown.tick_ms_peak)},
                {"frame", std::format("{:.2f} ms (peak {:.2f}), {:.0f} fps", shown.frame_ms,
                                      shown.frame_ms_peak, shown.fps)},
                {"exposure",
                 std::format("EV {:.1f}{}, scene {:.0f} cd/m2", renderer->exposure().ev100,
                             settings.fixed_ev100 != 0.0 ? " (fixed)" : "",
                             renderer->exposure().average_luminance)},
            };
            const double aspect = renderer->height() > 0
                                      ? static_cast<double>(renderer->width()) /
                                            static_cast<double>(renderer->height())
                                      : 16.0 / 9.0;
            if (model_viewer) {
                view.free = model_viewer->camera();
            }
            if (bench) {
                if (const auto c = bench->sweep_view()) {
                    view.free = viper::app::FreeCamera{c->lat_deg, c->lon_deg, c->altitude_ft,
                                                       c->heading_deg};
                }
            }
            // Not over a camera of the command line.
            if (chase_step && (chase.on() || !view.free)) {
                view.centre();
                chase.step(jet_now.entities, jet_now.player.id.value, *chase_step);
                VIPER_LOG_INFO("app", "view: {}",
                               chase.on() ? "behind another aircraft" : "cockpit");
                view.free.reset();
            }
            chase_step.reset();
            if (chase.on()) {
                chase.follow(jet_now.entities, frame_dt);
                view.free.reset();
                if (chase.on()) {
                    view.free = above_ground(chase.camera());
                }
            }
            // Behind a screen that hides it, the world is drawn until it has loaded and no longer.
            const bool world_hidden =
                menu && menu->hides_the_world() && frames_settled >= kSettledFrames;
            const bool draw_scene = (game != nullptr || view.free.has_value()) && !world_hidden;
            if (world_hidden && !shot_wanted.empty()) {
                renderer->request_screenshot(shot_wanted, "a menu");
                VIPER_LOG_INFO("app", "screenshot {}: a menu", shot_wanted.string());
                shot_wanted.clear();
            }
            if (vr_draw && bench && !bench_eyes) {
                bench_eyes = viper::app::level_eyes(xr_frame->eyes);
            }
            if (vr_draw && bench_eyes) {
                xr_frame->drawn = *bench_eyes;  // submit the frozen poses too
            }
            if (vr_draw && !view.vr_origin) {
                view.set_vr_origin(xr_frame->eyes);
            }
            if (draw_scene) {
                const flight::JetView jet_view = game ? jet_now.player : flight::JetView{};
                std::optional<std::array<viper::xr::EyeView, 2>> two_eyes;
                if (o.two_eyes) {
                    two_eyes = viper::app::headset_eyes(
                        view.free ? view.free->pitch_deg : view.head.pitch_deg,
                        view.free ? view.free->roll_deg : view.head.roll_deg);
                }
                view.build(jet_view, destination, aspect, scene,
                           bench_eyes ? &*bench_eyes
                           : vr_draw  ? &xr_frame->eyes
                           : two_eyes ? &*two_eyes
                                      : nullptr);
                // One source of time: the sim date published with the jet (the
                // testbed has no clock: its date is the --utc option). A view of
                // --views has its own.
                const bool of_the_sim = game != nullptr && views->empty();
                const double days = of_the_sim ? jet_now.player.sim_days : utc_days;
                scene.sun_dir = sim::sun_direction_ecef(days);
                scene.seconds = days * 86400.0;
                if (!scene.views.empty()) {
                    last_seen = {scene.views[0].eye, days};
                }
                scene.cloud_drift = weather_sky && sky.name == render::clouds::kOfTheTheatre.name
                                        ? weather_sky->drift(days)
                                        : std::array<double, 2>{};
                // The displays' clock: the world's date, or --utc plus the
                // elapsed time in the testbed. In game: the FCR page, search
                // state included (review 189 m1).
                viper::app::build_displays(of_the_sim ? days : days + sim::seconds(tick) / 86400.0,
                                           jet_view, game != nullptr, destination, ded_steerpoint,
                                           renderer->exposure().ev100, scene);
                scene.settings = settings;
                if (menu && menu->screen() == Screen::Cover) {
                    scene.settings.exposure_at_once = true;  // right when the cover goes
                }
                if (!shot_wanted.empty() && !scene.views.empty()) {
                    const std::string about =
                        view_text(scene, days, renderer->exposure().ev100, sky);
                    renderer->request_screenshot(
                        shot_wanted, std::format("{} # theatre {}{}, GPU {:.2f} ms", about,
                                                 theatre_dir.filename().string(),
                                                 headset ? ", headset" : "", renderer->gpu_ms()));
                    VIPER_LOG_INFO("app", "screenshot {}: {}", shot_wanted.string(), about);
                    shot_wanted.clear();
                }
                // The sun maps are centred on the ground below the eyes, and their finest
                // levels are off high above it.
                scene.height_agl_m.reset();
                if (stress_info && settings.stress_shadows && environment && !scene.views.empty()) {
                    const sim::geo::Geodetic eye = sim::geo::to_geodetic(scene.views[0].eye);
                    const std::optional<double> ground = environment->surface().height(
                        sim::to_degrees(eye.latitude), sim::to_degrees(eye.longitude), 31, 16.0);
                    if (ground) {
                        scene.height_agl_m = std::max(eye.height.si() - *ground, 0.0);
                    }
                }
                scene.models.clear();
                scene.cockpit_placeholder = !cockpit_model;
                if (cockpit_model && scene.cockpit) {
                    render::ModelInstance c;
                    c.model = *cockpit_model;
                    c.body_to_ecef = scene.body_to_ecef;
                    c.position = scene.design_eye - scene.body_to_ecef * view.design_eye;
                    scene.models.push_back(c);
                }
                if (model_viewer) {
                    scene.models.push_back(model_viewer->instance());
                } else if (placed_model && !scene.views.empty()) {
                    if (!model_placed) {
                        *placed_model =
                            viper::app::ahead_of(scene.views[0], placed_model->model, 25.0, 0.0);
                        model_placed = true;
                    }
                    scene.models.push_back(*placed_model);
                }
                if (bandit_model) {
                    for (const sim::EntityPose& e : jet_now.entities) {
                        const bool from_inside = e.id == jet_now.player.id.value && !chase.on();
                        const bool aircraft =
                            e.kind == flight::kind::kF16 || e.kind == flight::kind::kBandit;
                        if (aircraft && !from_inside) {
                            scene.models.push_back(
                                {*bandit_model, e.ecef, render::to_matrix(e.attitude), {}});
                        }
                    }
                }
                scene.extra_views.clear();
                if (mirror && !scene.views.empty()) {
                    // A rear-view mirror: the pilot's eye looking back, terrain
                    // and sky only, at a quarter of the pixels and 20 Hz.
                    render::ViewSpec m;
                    m.name = "mirror";
                    m.camera = scene.views[0];
                    const render::Mat3d& c = scene.views[0].ecef_to_cam;
                    m.camera.ecef_to_cam = render::Mat3d{{-c.r[0], c.r[1], -c.r[2]}};
                    m.camera.fov =
                        render::Fov::symmetric(25.0 * 3.14159265358979323846 / 180.0, 16.0 / 9.0);
                    m.features = render::features::kTerrain | render::features::kSky;
                    m.size = {480, 270};
                    m.quality = 0.5;
                    m.rate_hz = 20.0;
                    scene.extra_views.push_back(m);
                }
            }
            if (model_viewer && model_viewer->part_count() > 0) {
                overlay.emplace_back("part (Tab, -/=)", model_viewer->selected_text());
            }
            if (game) {
                const flight::JetView& v = jet_now.player;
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
                    "input", std::format("{} device(s); latency {:.2f} ms mean, {:.2f} max (5 s)",
                                         device_count, lat.mean_shown, lat.max_shown));
                overlay.emplace_back("entities",
                                     std::format("{} ({} shown)", alive, jet_now.entities.size()));
                overlay.emplace_back(
                    "sim thread", std::format("wakes late {:.3f} ms mean, {:.3f} max (5 s)",
                                              lat.wake_late_mean_shown, lat.wake_late_max_shown));
            } else {
                const testbed::PlayerView& pv = player_now.player;
                const sim::geo::Geodetic g = sim::geo::to_geodetic(pv.ecef);
                overlay.emplace_back(
                    "entities", std::format("{} ({} shown)", alive, player_now.entities.size()));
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
            const render::MemoryBudget mem = renderer->gpu_memory_budget();
            overlay.emplace_back("gpu time", std::format("{:.2f} ms", renderer->gpu_ms()));
            overlay.emplace_back("gpu memory",
                                 std::format("{} MB ours, {} of {} MB budget", mem.ours >> 20,
                                             mem.used >> 20, mem.budget >> 20));
            for (const render::PassStats& ps : renderer->pass_stats()) {
                overlay.emplace_back(std::format("  {}", ps.name),
                                     std::format("{:.3f} ms, {} draws, {} k tris", ps.gpu_ms,
                                                 ps.draws, ps.triangles / 1000));
            }
            for (const render::DrawCounts& c : renderer->draw_counts()) {
                overlay.emplace_back("counted", render::draw_counts_text(c));
            }
            if (const render::TerrainStats* ts = renderer->terrain_stats()) {
                overlay.emplace_back(
                    "terrain", std::format("{} drawn, {} resident, {} pending, deepest level {}, "
                                           "{:.1f} ms per node load",
                                           ts->drawn, ts->resident, ts->pending, ts->deepest_level,
                                           ts->load_ms_mean));
                overlay.emplace_back("  mesh", render::mesh_summary(*ts));
            }
            if (const render::StressStats* ss = renderer->stress_stats()) {
                overlay.emplace_back(
                    "stress",
                    std::format(
                        "{}/{} blocks of buildings and ribbons, {}/{} trees kept ({} simple); "
                        "trees to {} m; {}",
                        ss->blocks_visible, ss->blocks_total, ss->instanced_visible,
                        ss->instanced_total, ss->instanced_far, ss->tree_distance_m,
                        ss->indirect_count ? "indirect count" : "no drawIndirectCount"));
            }
            if (view.free) {
                overlay.emplace_back(
                    "camera", chase.on() ? "behind another aircraft (V: next)" : "free (--view)");
            }
            if (xr_session) {
                const VkExtent2D e = xr_session->eye_extent();
                overlay.emplace_back(
                    "vr",
                    std::format(
                        "{}, {}x{} per eye, {}{}", xr_runtime->system_name(), e.width, e.height,
                        xr_session->focused()   ? "focused"
                        : xr_session->running() ? "running"
                                                : "waiting for the headset",
                        vr_late.late().period_ns() > 0
                            ? std::format(", {}, {:.1f} % missed in the last 10 s, display {:.1f} "
                                          "ms ahead",
                                          vr_late.late().rate_text(),
                                          100.0 * vr_late.late().missed_lately(),
                                          display_lead.value() * 1e-6)
                            : std::string{}));
            }
            overlay.emplace_back(
                "validation",
                std::format("{} warnings, {} errors", platform::VulkanDevice::validation_warnings(),
                            platform::VulkanDevice::validation_errors()));
            lock.lock();
            ui.draw(overlay);
            if (const std::uint64_t t = mirror ? renderer->view_texture("mirror") : 0; t != 0) {
                ImGui::SetNextWindowSize(ImVec2{496.0F, 310.0F}, ImGuiCond_FirstUseEver);
                if (ImGui::Begin("Mirror")) {
                    ImGui::Image(static_cast<ImTextureID>(t), ImVec2{480.0F, 270.0F});
                }
                ImGui::End();
            }
            if (binding_screen) {
                binding_screen->draw(frame);
            }
            if (sound_panel) {
                sound_panel->draw();
            }
            performance_panel.draw(*renderer);
            seat_panel.draw();
            if (!menu_open()) {
                viper::app::draw_radio(radio);
            }
            lock.unlock();
            if (screens) {
                screens->update(static_cast<int>(renderer->width()),
                                static_cast<int>(renderer->height()));
                screens->render();
            }
            vr_mark(viper::bench::VrStage::Build);
            std::vector<render::EyeOutput> eyes;
            if (vr_draw && draw_scene) {
                for (const viper::xr::EyeImage& e : xr_session->acquire()) {
                    eyes.push_back({e.image, e.view, e.format, e.extent});
                }
            }
            vr_mark(viper::bench::VrStage::Images);
            renderer->end_frame(draw_scene ? &scene : nullptr, {0.05F, 0.09F, 0.16F, 1.0F}, eyes);
            if (draw_scene) {
                const bool settled = renderer->terrain_idle() && renderer->sky_settled();
                frames_settled = settled ? frames_settled + 1 : 0;
            }
            vr_mark(viper::bench::VrStage::Submit);
            const auto log_view = [&] {
                if (last_seen && !scene.views.empty()) {
                    VIPER_LOG_INFO(
                        "render", "seen: {}",
                        view_text(scene, last_seen->days, renderer->exposure().ev100, sky));
                }
            };
            if (xr_frame) {
                xr_session->end_frame(*xr_frame);  // the eyes' GPU work is submitted
                vr_mark(viper::bench::VrStage::HandOver);
                const std::vector<std::string> reports =
                    vr_late.finish(static_cast<std::int64_t>(xr_frame->display_monotonic_ns),
                                   xr_frame->period_ns, renderer->gpu_span_ms());
                for (const std::string& report : reports) {
                    VIPER_LOG_WARN("xr", "{}", report);
                }
                if (!reports.empty()) {
                    log_view();
                }
            }
            viper::bench::FrameRecord record = frame_records.next(*renderer);
            if (bench || o.spike_ms > 0.0) {
                if (bench && !bench->finished()) {
                    bench->after_frame(*renderer, record, vr_draw ? &*xr_frame : nullptr);
                }
                if (bench && views->empty()) {
                    quit = quit || bench->finished();
                } else if (bench && bench->finished() && !view_shot) {
                    shot_wanted = views_dir / ((*views)[next_view - 1].name + ".png");
                    view_shot = true;
                } else if (view_shot && shot_wanted.empty() && !renderer->screenshot_due()) {
                    const auto messages = [](std::uint64_t n) {
                        return static_cast<std::uint32_t>(n);
                    };
                    const bool written =
                        !bench->failed() &&
                        bench->write(*renderer, settings,
                                     messages(platform::VulkanDevice::validation_warnings()),
                                     messages(platform::VulkanDevice::validation_errors()), true);
                    view_failed = view_failed || !written;
                    bench.reset();
                }
                if (o.spike_ms > 0.0 && record.span_ms > o.spike_ms) {
                    // The record is of the frame the GPU times are of, not this one.
                    VIPER_LOG_WARN(
                        "render", "spike: {}",
                        viper::bench::format_frame(frames - render::kFramesInFlight, record));
                }
            }
            if (!bench && last_seen && !scene.views.empty()) {
                const std::uint32_t missed =
                    vr_late.late().missed_periods() -
                    std::exchange(periods_missed, vr_late.late().missed_periods());
                recording.after_frame(
                    {frames, platform::seconds_since_start(), missed,
                     view_text(scene, last_seen->days, renderer->exposure().ev100, sky)},
                    std::move(record));
                if (missed > 0) {
                    recording.keep();
                }
            }
            for (const render::PassStats& ps : renderer->pass_stats()) {
                double& peak = pass_peak_ms[ps.name];
                peak = std::max(peak, ps.raw_ms);
            }
            const render::MemoryBudget gpu_memory = renderer->gpu_memory_budget();
            if (!memory_low && gpu_memory.left() < render::MemoryBudget::kLowBytes) {
                VIPER_LOG_WARN(
                    "render",
                    "GPU memory is nearly full: {} MB in use here, {} MB left. Frames may "
                    "become very slow; other programs may hold the rest",
                    gpu_memory.used >> 20, gpu_memory.left() >> 20);
            }
            // Low until twice the limit is free again, or it would warn on every wobble.
            memory_low = gpu_memory.left() < render::MemoryBudget::kLowBytes * (memory_low ? 2 : 1);
            if (now_s - start_s >= next_pass_log) {
                next_pass_log += 5.0;
                std::string line = std::format("gpu {:.2f} ms:", renderer->gpu_ms());
                for (const render::PassStats& ps : renderer->pass_stats()) {
                    line += std::format(" {} {:.3f}", ps.name, ps.gpu_ms);
                }
                if (const render::TerrainStats* ts = renderer->terrain_stats()) {
                    line += std::format(
                        "; terrain {} drawn, {} resident, {} pending, level {}, load {:.1f} ms, "
                        "{} shadow updates ({} since start)",
                        ts->drawn, ts->resident, ts->pending, ts->deepest_level, ts->load_ms_mean,
                        ts->shadow_updates, ts->shadow_updates_total);
                    line += ", " + render::mesh_summary(*ts);
                }
                line += std::format("; memory {} MB used, {} MB left", gpu_memory.used >> 20,
                                    gpu_memory.left() >> 20);
                const render::clouds::QualityNumbers clouds = settings.clouds_tuned.value_or(
                    render::clouds::quality_numbers(settings.clouds_quality));
                line += std::format(
                    "; settings: render scale {:.2f}, headset sharp to {:.2f}, msaa {}, terrain "
                    "{:.1f} px, houses from {:.1f} px, clouds {}",
                    settings.render_scale, settings.sharp_to, settings.msaa,
                    settings.terrain_lod_pixels, settings.stress_min_pixels,
                    settings.clouds_on
                        ? std::format("{} at {:.2f}, close {:.2f}, far {} steps",
                                      render::clouds::quality_name(settings.clouds_quality),
                                      render::clouds::effective_scale(settings.clouds_march_scale,
                                                                      settings.clouds_quality),
                                      clouds.close_scale, clouds.far_steps)
                        : "off");
                line += "; peak since last line:";
                for (const auto& [name, ms] : pass_peak_ms) {
                    line += std::format(" {} {:.3f}", name, ms);
                }
                pass_peak_ms.clear();
                VIPER_LOG_INFO("render", "{}", line);
                for (const render::DrawCounts& c : renderer->draw_counts()) {
                    VIPER_LOG_INFO("render", "counted {}", render::draw_counts_text(c));
                }
                for (const render::clouds::RayCounts& c : renderer->cloud_rays()) {
                    VIPER_LOG_INFO("render", "{}", render::clouds::ray_text(c));
                }
                log_view();
            }
            ++frames;
        } else {
            if (!renderer->ok()) {
                quit = true;  // logged by the renderer: a pipeline or target failed
                renderer_failed = true;
            }
            if (xr_frame) {
                xr_session->end_frame(*xr_frame);  // nothing drawn: no layer
            }
            platform::sleep_for_ns(5'000'000);  // minimised: don't spin
            frames_settled = 0;                 // and what waits for the world goes on waiting
            covered_since = now_s;
        }

        const std::uint64_t frame_ns = platform::monotonic_ns() - frame_start;
        lock.lock();
        if (menu && menu->screen() == Screen::Cover) {
            constexpr double kLongestCover = 5.0;  // s
            if (frames_settled >= kSettledFrames || now_s - covered_since >= kLongestCover) {
                go_on_flying();
            }
        }
        profiler.record_frame(frame_ns);
        stats.frame(static_cast<double>(frame_ns) * 1e-6);
        stats.update(now_s);
        latency.update(now_s, sim_thread);
        (void)profiler.maybe_report(platform::seconds_since_start());
    }
    sim_thread.stop();
    profiler.report_now(platform::seconds_since_start());

    if (flights) {
        flights->end();
    }

    const std::uint64_t warnings = platform::VulkanDevice::validation_warnings();
    const std::uint64_t errors = platform::VulkanDevice::validation_errors();
    VIPER_LOG_INFO("app",
                   "quit: {} frames, tick {}, {} swapchain rebuilds, {} scene pipeline builds, "
                   "validation {} warnings / {} errors, final hash {:016x}",
                   frames, world.tick(), renderer->swapchain_rebuilds(),
                   renderer->pipeline_builds(), warnings, errors, world.state_hash());
    if (xr_session) {
        const viper::bench::LateFrames& late = vr_late.late();
        VIPER_LOG_INFO("xr", "{} of {} frames late, {} periods missed ({:.1f} %) at {}",
                       late.late(), late.frames(), late.missed_periods(),
                       100.0 * late.missed_share(), late.rate_text());
    }
    binding_screen.reset();
    if (audio_device && audio_device->ok()) {
        const viper::audio::Mixer::Meter am = mixer->meter();
        VIPER_LOG_INFO("audio", "{} callbacks, {:.1f} s of sound rendered",
                       audio_device->callbacks(),
                       static_cast<double>(am.frames) / viper::audio::kSampleRate);
        if (o.self_test && audio_device->callbacks() == 0) {
            VIPER_LOG_ERROR("selftest", "FAILED: the audio device never asked for sound");
            return 6;
        }
    }
    sound_panel.reset();
    audio_device.reset();  // stop the audio thread first
    const bool renderer_shot_pending = renderer->screenshot_pending();
    xr_session.reset();  // before the renderer and the device it draws with
    menu.reset();
    screens.reset();  // RmlUi releases its textures through the renderer
    if (renderer_failed) {
        VIPER_LOG_ERROR("app", "the renderer stopped (see the log above)");
        return 5;
    }
    if (!o.screenshot.empty() &&
        (!shot_requested || renderer_shot_pending || !std::filesystem::exists(o.screenshot))) {
        VIPER_LOG_ERROR("app", "screenshot {} was not written", o.screenshot);
        return 4;
    }
    if (bench) {
        if (bench->failed()) {
            VIPER_LOG_ERROR("bench", "the terrain never settled; no row written");
            return 7;
        }
        if (!bench->finished()) {
            VIPER_LOG_ERROR("bench", "stopped before the run was complete; no row written");
            return 7;
        }
        std::unique_lock lock{sim_thread.mutex()};
        const bool sim_paused = clock.paused();
        lock.unlock();
        if (!bench->write(*renderer, settings, static_cast<std::uint32_t>(warnings),
                          static_cast<std::uint32_t>(errors), sim_paused)) {
            return 7;
        }
    }
    if (view_failed) {
        VIPER_LOG_ERROR("bench", "a view has no row: its terrain never settled, or see above");
        return 7;
    }
    bool stress_mismatch = false;
    if (const render::StressStats* ss = renderer->stress_stats()) {
        VIPER_LOG_INFO(
            "app",
            "stress: {}/{} blocks of buildings and ribbons and {}/{} trees kept in the last frame "
            "(trees to {} m), cull checked against the CPU in {} frames, {} differed",
            ss->blocks_visible, ss->blocks_total, ss->instanced_visible, ss->instanced_total,
            ss->tree_distance_m, ss->checked_frames, ss->mismatched_frames);
        stress_mismatch = o.stress_verify && (ss->mismatched_frames > 0 || ss->checked_frames == 0);
    }
    renderer.reset();  // the bench row above reads the renderer's counters
    if (stress_mismatch) {
        VIPER_LOG_ERROR("stress", "FAILED: the GPU cull disagreed with the CPU reference");
        return 8;
    }
    if ((o.self_test || !o.screenshot.empty() || bench || !views->empty()) &&
        (errors > 0 || warnings > 0 || frames == 0)) {
        VIPER_LOG_ERROR("selftest", "FAILED: {} frames, {} validation warnings, {} errors", frames,
                        warnings, errors);
        return 3;
    }
    if (tour && (tour->stuck() || !tour->finished())) {
        test_failure = std::format("the menus came to an end after {} keys", tour->keys_pressed());
    }
    if (!test_failure.empty()) {
        VIPER_LOG_ERROR("selftest", "FAILED: {}", test_failure);
        return 9;
    }
    if (o.self_test) {
        VIPER_LOG_INFO("selftest", "passed");
    }
    return 0;
}
