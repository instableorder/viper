# engine/input

Controls for the pilot (M6, DR-02 commands, DR-08 recordings).

* `viper_input` (no SDL, unit-tested headless):
  * `controls.hpp`: a game's named axes and actions (`ControlSet`). Their
    order is part of the recording format: append only.
  * `bindings.hpp`: the plain-text bindings file (format in the header),
    parser and writer, and axis shaping (invert, deadzone, saturation, curve,
    piecewise map for throttle detents).
  * `mapper.hpp`: devices + keyboard + bindings -> one value per axis and a
    held flag per action, once per sim tick. Several sources per axis, the
    last one moved wins. Devices are found by vendor/product id and serial
    (or position among identical devices by path), so bindings survive a
    change of USB order; an unplugged device's axes go neutral (or hold, for
    the throttle) and come back when it is plugged in again.
    `CommandEmitter` turns that into sim commands, only on change, axes
    quantised to 1/4096. Recording the commands is what makes a replay
    independent of the devices.
* `viper_input_sdl` (built with the window): SDL3 raw joysticks with
  hot-plug, and the keyboard by scancode. Joystick events are read even
  without window focus. In `viper` the sim thread reads the joysticks
  (`SDL_UpdateJoysticks`, then only the joystick events) right before each
  400 Hz tick, so an axis move reaches a tick within 2.5 ms at any frame
  rate; the main thread takes the other events (window, keyboard).

`apps/input_probe` (`viper_input_probe`) lists the connected devices with
their ids and prints every axis, button and hat change: the quickest way to
see what a new HOTAS reports.

The F-16's controls, keyboard defaults and the commands they send are in
`game/flight`.

Linux: SDL reads `/dev/input/event*`. Desktop sessions normally grant the
logged-in user access to joysticks (udev `uaccess`); if the probe sees no
devices but `sudo evtest` does, that access is missing.
