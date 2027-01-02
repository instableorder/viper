# Viper

An original, open-source, high-fidelity F-16 study simulator for Linux and
Windows: deterministic 400 Hz sim, flight model from public NASA data, Vulkan
renderer, and later a dynamic campaign, radar and VR.

Status: **Phase 1**: engine core (M2), the F-16 flight model from NASA
TP-1538 (M3), terrain for southern Nevada (M4) and HOTAS and keyboard input
(M6). The jet can be flown, but there is no picture yet: the window shows the
flight numbers over a clear colour until the terrain renderer and the cockpit
and HUD (M5) arrive. The first
playable (take off from Nellis, fly southern Nevada, land) is the goal of
Phase 1.

## Build

Requirements: CMake 3.28+, Python 3.10+, and

* **Linux:** Clang 17+ and Ninja (CachyOS/Arch: `sudo pacman -S clang cmake ninja python`).
  The window needs SDL3: the system's if installed (`sudo pacman -S sdl3`),
  otherwise it is built from source, which needs the X11/Wayland development
  files (see the apt list in `.github/workflows/ci.yml` for Ubuntu).
* **Windows 11:** Visual Studio 2022 or 2026 with the *Desktop development with C++*
  workload and the *C++ Clang tools for Windows* component (clang-cl)

One command configures, builds and runs every test, including the
determinism check:

```sh
# Linux
cmake --workflow --preset linux-clang

# Windows (PowerShell or cmd, no developer prompt needed)
cmake --workflow --preset windows-clang-cl
```

Other presets: `linux-clang-debug`, `linux-gcc` (secondary compiler, no
goldens), and `ci-*` variants that treat warnings as errors. Build output goes
to `build/<preset>/`.

Third-party code (SDL3, Vulkan-Headers, volk, Vulkan Memory Allocator, Dear ImGui, stb_image, cgltf, glslang
for the shaders unless `glslangValidator` is installed, optionally Tracy) is
fetched at configure time, pinned by tag and SHA-256 (glslang by commit), in
`cmake/ViperDependencies.cmake`. Running needs a Vulkan 1.3 driver; building
needs no Vulkan SDK. `-DVIPER_WITH_WINDOW=OFF` builds only the sim, the
headless app and the tests; `-DVIPER_WITH_TRACY=ON` adds the Tracy profiler
client (connect with the Tracy GUI v0.15).

## Run

```sh
build/linux-clang/apps/viper                 # the main menu: pick a flight and fly it
build/linux-clang/apps/viper --fly           # at once: the F-16 on the Nellis runway, engine running
build/linux-clang/apps/viper --air 36.2,-115.08,6000,30,350   # in the air: lat,lon,ft,hdg,kt
build/linux-clang/apps/viper --air 36.75,-115.45,20000,0,400 --wingman   # with an AI pilot beside you
build/linux-clang/apps/viper --fly --wingman 3   # three behind you on the runway: they take off, follow and land after you
build/linux-clang/apps/viper --wind 300,15                      # steady wind: from 300 true at 15 kt
build/linux-clang/apps/viper --weather 1 --utc 2026-02-09T18:00 # clouds, rain and haze of a weather that goes on
build/linux-clang/apps/viper --fires --wind 230,8               # smoke of fires in the desert around Las Vegas
build/linux-clang/apps/viper --view 36.0,-115.3,9000,60,-8    # free camera, no cockpit
build/linux-clang/apps/viper --screenshot shot.png            # PNG once the terrain has loaded, then quit
build/linux-clang/apps/viper --record flight.vrec
build/linux-clang/apps/viper_headless --world flight --replay flight.vrec  # no devices needed
build/linux-clang/apps/viper --testbed       # the M2 world, 1,000 test aircraft
build/linux-clang/apps/viper --validation    # with Vulkan validation layers
build/linux-clang/apps/viper --self-test --validation   # fullscreen/resize/console/bindings check
build/linux-clang/apps/viper_headless --seconds 60 --record run.vrec
build/linux-clang/apps/viper_headless --replay run.vrec  # checks every hash
build/linux-clang/apps/viper_input_probe     # list joysticks, print what they send
build/linux-clang/apps/viper --sound-bench   # cockpit sound driven by sliders (F4 panel)
build/linux-clang/apps/viper_headless --sound-demo demo.wav    # 60 s scripted flight, as sound
build/linux-clang/apps/viper_headless --world flight --replay flight.vrec --sound-out flight.wav
```

Weather: `--weather SEED` puts the weather of the theatre into the sky, at the time of the flight. Highs, lows and their fronts cross the map, the sun makes
cumulus and showers of the afternoon air, and it is another weather 100 miles on, or three hours later. The same seed always gives the same weather.
What is usual where is a table for each theatre (`data/climate`); `--weather-lively F` makes more or less of it, `--weather-climate iceland` puts
another one over any terrain. For now it is in the sky only: wind, visibility for sensors and wet runways are as before. To find a day, ask for reports:

```sh
build/linux-clang/tests/viper_weather data/climate/nevada.csv --at 36.24,-115.03 --from 2026-02-09T15:00 --hours 24 --every 3 --seed 1
```

Sound: the cockpit sound is synthesised from the flight model's state (no
recordings are played; the engine's tones and the noise are measured from
cockpit videos): the fan's whine and the core's hum, engine roar and exhaust,
airflow over the canopy, gear and speed-brake drag, buffet, air conditioning,
runway joints and the gear. It plays on the system's default output
(`--audio-device NAME` picks another, `--volume DB`, `--no-sound`) and fades
out while paused. <kbd>F4</kbd> opens the sound panel. Its *helmet* slider goes
from the open cockpit of the videos (0 %) to the quiet under a flight helmet
(100 %) and is remembered. Below it are the levels per layer, a bench that
drives the sound from sliders, and every tuning value; *Save* writes
`~/.config/viper/cockpit_sound.txt` (`%APPDATA%\Viper\cockpit_sound.txt` on
Windows). See `game/sound/README.md`.

VR: `viper --vr` draws the cockpit in the headset through OpenXR (SteamVR or
Monado as the active OpenXR runtime) and mirrors the left eye in the window.
It needs the OpenXR loader at run time (Arch: `sudo pacman -S openxr`,
Ubuntu: `libopenxr-loader1`, Windows: `openxr_loader.dll` next to
`viper.exe`); building does not. The headset sets the frame rate; each eye
is drawn at the runtime's recommended size times `--render-scale`, with 4x
MSAA. What the lenses never show is not shaded, if the runtime says where
that is (`--no-eye-mask` turns this off, to compare). Your head sits at the
F-16's design eye when the app starts; keypad <kbd>5</kbd> recentres. Without
a runtime or headset it says so and runs on the flat screen.

Missions: *Plan* in the main menu opens the mission planner. A click on the map adds a steerpoint after the selected one; drag it to
move it. A click on a leg puts one in between, and dragging a leg bends it. The right button opens a menu for a steerpoint, on the map or
in the table: type, values, insert, delete. In the table, click a value and type another one: altitude, speed, or a time to be there. Without a speed or a time of its own, a
leg gets one that fits. Legs the jet cannot fly are red. Take-off time, wind and stores stand above the table; stores are hung
one by one on the nine stations.
*Save* keeps a plan in `~/.config/viper/plans` (`%APPDATA%\Viper\plans` on Windows), *Load* also has the last one flown; `--route FILE` takes
the same files. *Fly* begins on the runway or in the air at the selected steerpoint, and *End flight* leads back to the plan. Keys: arrows select, <kbd>Enter</kbd> types, <kbd>Tab</kbd> goes on, <kbd>Ins</kbd> and <kbd>Del</kbd>, <kbd>Space</kbd> opens the menu, <kbd>Ctrl</kbd>+<kbd>Z</kbd> and <kbd>Ctrl</kbd>+<kbd>Y</kbd>.

Menus: without options, the game begins in the main menu. Options such as `--wind`, `--weather`, `--utc` or `--loadout`
hold for the flights it offers; `--fly`, `--air`, `--fight`, `--load`, `--record` and `--acmi` fly at once. In flight,
<kbd>Esc</kbd> pauses: resume, controls, start again, the map, or end the flight and go back to the main menu. The mouse works them, and
so do the arrows, <kbd>Enter</kbd> and <kbd>Esc</kbd>. The map: drag or arrows to pan, wheel or <kbd>+</kbd> and <kbd>-</kbd> to zoom. Who crashes sees it from outside,
and after five seconds the same menu. In the headset there are no menus yet.

Flying (default keyboard bindings): arrows stick, <kbd>Z</kbd>/<kbd>X</kbd>
rudder, <kbd>Page Up</kbd>/<kbd>Page Down</kbd> throttle (military at 77 %,
afterburner above), <kbd>G</kbd> gear, <kbd>B</kbd> speed brake, <kbd>W</kbd>
wheel brakes, <kbd>N</kbd> nosewheel steering, <kbd>;</kbd> <kbd>.</kbd>
<kbd>,</kbd> <kbd>/</kbd> <kbd>[</kbd> <kbd>]</kbd> trim, <kbd>P</kbd> pause,
<kbd>F2</kbd> binding screen. With `--route FILE` (as `data/routes/ranges.route`) the HUD steers
from steerpoint to steerpoint: bank until the small circle sits on the flight path marker,
and keep it there. <kbd>E</kbd> and <kbd>Q</kbd> go to the next and the previous one, <kbd>D</kbd> shows its
position, altitude and time on the DED. The binding screen shows every connected
joystick with live axes and buttons; *assign* binds the next axis moved or
button pressed, and *Save* writes `~/.config/viper/bindings.txt`
(`%APPDATA%\Viper\bindings.txt` on Windows), a plain text file described in
`engine/input/include/viper/input/bindings.hpp`.

The world drawn is the baked theatre: `--theatre DIR`, else `$VIPER_THEATRE`,
else `~/.cache/viper/out/nevada` if baked there, else the small test theatre
in `data/terrain/nellis-test`. Looking around: right mouse drag, wheel to zoom,
keypad 4/6/8/2 and 5 to centre, <kbd>V</kbd> to go behind the next wingman or bandit, <kbd>Shift</kbd>+<kbd>V</kbd> the previous
(drag swings around it, wheel goes nearer) and at last back to the cockpit, or OpenTrack (`--opentrack`, its "UDP over
network" output on port 4242). `--utc 2026-10-15T18:30` sets the sun.

Keys: <kbd>`</kbd> or <kbd>F1</kbd> console, <kbd>F3</kbd> overlay (frame and
per-pass GPU times, terrain streaming; off when the game begins in the main menu), <kbd>F4</kbd> sound panel, <kbd>F5</kbd> performance panel (render settings as sliders), <kbd>F6</kbd> seat panel (seat forward and up, size of the world in the headset; kept in `~/.config/viper/seat.txt`), <kbd>F12</kbd> screenshot (next to the
log), <kbd>F11</kbd> or
<kbd>Alt</kbd>+<kbd>Enter</kbd> fullscreen, <kbd>Pause</kbd> pause (testbed). In the
console, `help` lists commands and `list` the tunables, `render` shows and sets
exposure, relief, haze (`mie`), HUD brightness and field of view, `time HH:MM`
moves the sun; `set` changes go
through the command queue, so recordings replay them. Each run writes one log
file (path printed at start) with the tick rate, frame times and every
warning.

## Determinism

The sim must be bit-for-bit deterministic for the same build on the same
platform (design record DR-02). The build enforces this:

* `cmake/ViperCompilerFlags.cmake` sets the floating-point flags (no
  fast-math, FP contraction off, x86-64-v3 baseline), requires Clang/clang-cl,
  and refuses forbidden flags passed in by hand.
* `engine/core/include/viper/core/fp_guard.hpp` stops compilation if
  fast-math slipped in anyway; `tests/unit/test_fp_rules.cpp` checks at run
  time that multiply-adds are not fused.
* The `determinism` test replays `tests/determinism/inputs/sixty_seconds.cmd`
  (60 s of sim time) twice, requires identical state hashes at every 1,000th
  tick, compares them with the golden for the platform in
  `tests/determinism/golden/`, and checks that two deliberately drifted builds
  (reassociated sum, FMA contraction allowed) are caught.
* `tools/lint/check_sim_rules.py` bans wall-clock reads outside
  `engine/platform`, unordered containers and unseeded random sources in
  engine and game code.
* The unit tests include the M2 acceptance checks: 1,000 entities at a mean
  tick under 0.5 ms (Release), save at random ticks then load and run 10,000
  ticks to identical hashes, and a console tunable change that replays to the
  same hash.

After an intended change to sim behaviour, re-record the goldens:
`python3 tools/ci/determinism_check.py --record ...` (the arguments are in
`tests/CMakeLists.txt`). For platforms you cannot run locally, CI uploads the
produced hashes as the `determinism-*` artifact.

## Terrain

The sim's ground comes from a baked theatre database (M4, design record
DR-12): USGS 3DEP elevation (1/3 arc-second everywhere, 1 m around Nellis)
converted to ellipsoid heights with NOAA GEOID18, ESA WorldCover surface
materials, the Nellis runways flattened from FAA threshold data, and NAIP
imagery for the renderer. `engine/terrain` answers height, normal, material,
ray and line-of-sight queries. A small Nellis theatre is committed in
`data/terrain/nellis-test/` for the tests; the full southern Nevada theatre
(35.5 to 38 N, 114.5 to 117.5 W) is baked with one command, see
[tools/terrain/README.md](tools/terrain/README.md).

## Layout

| Path | Contents |
| --- | --- |
| `engine/` | core (logging, math, binary I/O), sim (ECS, registry, world, snapshots, replay, console), fm (flight model), terrain (environment service), map (projection and relief), asset (glTF models, KTX2), platform, render, input, audio (mix, DSP, SDL3 device) |
| `game/` | `world` (the combat world and environment queries), `session` (the loaded world), `sensors` (pure sensor physics: infrared, radar, laser, geometry), `weapons` (the weapon definitions loaded from `data/weapons`), `targets` (the target drone), `flight` (the F-16 world flown with HOTAS or keyboard), `ai` (the AI pilots), `hud` (F-16 HUD symbology as lines), `sound` (the synthesised cockpit sound) and the M2 `testbed` world |
| `apps/` | `viper` (windowed), `viper_headless`, `viper_input_probe` |
| `tools/` | Python tools: CI checks, lint, flight-model table transcription, terrain bake |
| `data/` | tables and theatre data, each with its own licence |
| `tests/` | unit and determinism tests |

## Licence

Code: [MIT](LICENSE). Data and assets under `data/` keep the licences of their
sources and are listed in [data/LICENSES.md](data/LICENSES.md). See
[CONTRIBUTING.md](CONTRIBUTING.md) for the source rules.
