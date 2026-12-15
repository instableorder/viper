# engine/platform

Everything that touches the operating system. This is the only module allowed
to read the wall clock (`<chrono>`, `<ctime>`); `tools/lint/check_sim_rules.py`
enforces that everywhere else.

* `viper_platform` (no window, used by `viper_headless` and tests):
  monotonic clock, per-user state and log directories, the session log (one
  file per run, console + file + in-memory ring for the console UI),
  `FixedStepClock` (wall time to whole 400 Hz ticks plus the render alpha,
  time scale, pause, a cap that drops ticks after a hitch and logs it),
  `SimThread` (runs the sim on its own thread, woken for each tick by a
  precise sleep, `sleep_until_ns`: a high-resolution waitable timer on
  Windows, 1 ns timer slack on Linux; one mutex guards what it touches) and
  `RunProfiler` (tick and frame timing, logged every 5 s under `perf`).
* `viper_platform_window` (built with `VIPER_WITH_WINDOW`, the default):
  SDL3 window (Wayland, X11, Windows; borderless fullscreen toggle), Vulkan
  1.3 instance and device through volk (no Vulkan SDK needed to build;
  needs dynamic rendering and synchronization2), surface and swapchain with
  rebuild on resize. `--validation` turns on the Khronos validation layer;
  its messages go to the log under `vk` and are counted.

Logs go to `$XDG_STATE_HOME/viper/logs` (default `~/.local/state/viper/logs`)
or `%LOCALAPPDATA%\Viper\logs`, named `<app>-YYYYMMDD-HHMMSS.log`; override with
`--log-dir`.
