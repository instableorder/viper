# game/sound

The F-16's cockpit sound, synthesised from the flight model's state (DR-31:
no recordings). `cockpit_sound.hpp` lists the layers; in short:

| Layer | Driven by | What it is |
| --- | --- | --- |
| roar | engine power | broadband noise, low-passed; brighter and louder with power |
| fan, core | engine speed (estimated from power) | blade tones with a slow drift and a beat |
| afterburner | power above MIL | low rumble with a flickering level, a thump at light-off |
| airflow | dynamic pressure | band-passed noise, amplitude proportional to q |
| drag | gear position, speed brakes × q | low rumble |
| buffet | angle of attack past the buffet onset × q | low flickering rumble |
| ECS | engine power | air-conditioning hiss |
| runway | ground speed on the ground | rumble, a thump per slab joint (nose, then mains), touchdown |
| gear | gear position | hydraulic motor while moving, a clunk at each stop |

Everything goes through the helmet: a high-shelf cut and a low-pass (shell
and ear cups block highs far better than lows). `helmet = 0` in the tuning
gives the bare-head sound for comparison.

**What is estimated.** The engine model has one state, power P3 (0 idle,
50 MIL, 100 max AB), and no spool speeds. Engine speed here is
`(min(P3, 50) / 50) ^ rpm_curve` between idle and MIL, and the tone
frequencies, levels, buffet onset and runway slab spacing are estimates,
tuned by ear. No level is a measured cockpit level. When the engine model
gains spool speeds (N1, N2), the tones should follow them instead.

**Tuning.** In `viper`, <kbd>F4</kbd> opens the sound panel: the level of
each layer, a bench (sliders for power, airspeed, alpha, gear, speed brakes,
on the ground) and every tuning value. *Save* writes
`<config dir>/sound.txt` ("name = value" lines), which `viper` reads at start
and `viper_headless --sound-tuning FILE` uses for offline renders.

**Listening without the game.**

```sh
viper_headless --sound-demo demo.wav                       # scripted 60 s flight
viper_headless --world flight --replay f.vrec --sound-out f.wav  # a recorded flight
```

The demo: idle on the runway, MIL then afterburner take-off roll, lift-off
at ~150 kt, gear up, 500 kt, speed brakes, a high-alpha pull, back to idle.
