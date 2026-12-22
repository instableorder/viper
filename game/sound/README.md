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
| seeker | rail seeker lock (W10b P4b) | a steady tone while the pre-launch seeker holds a lock — the self-contained `SeekerTone` piece, liftable on its own |

Everything goes through the helmet: the measured attenuation of the HGU-55/P
flight helmet by octave band (see Sources). `helmet = 0` in the tuning gives
the bare-head sound for comparison; values between and above 1 scale the
depth of the cut.

**What is estimated.** The engine model has one state, power P3 (0 idle,
50 MIL, 100 max AB), and no spool speeds. Engine speed here is
`(min(P3, 50) / 50) ^ rpm_curve` between idle and MIL, and the tone
frequencies, levels, buffet onset and runway slab spacing are estimates,
tuned by ear. No level is a measured cockpit level. When the engine model
gains spool speeds (N1, N2), the tones should follow them instead.

**Sources.** Public-release reports only (DR-39 source rules).

| What | Source | Used for |
| --- | --- | --- |
| HGU-55/P attenuation by octave band, 125 Hz to 8 kHz: 11, 11, 23, 33, 35, 45, 53 dB (microphone in the ear, helmet alone) | Gallagher and McKinley, AFRL-RH-WP-TR-2013-0015 (2013), table 5 | the helmet filter (`kHelmetAttenuationDb`), fitted within 1 dB |
| HGU-55/P and JHMCS attenuation by hearing threshold; the JHMCS is not significantly different from the HGU-55/P | same report, table 2; Gallagher and McKinley, AFRL-RH-WP-TR-2012-0174 (DTIC ADA582655), table 10 | cross-check; one curve serves both helmets |
| JHMCS with ear plugs under it (communication ear plugs: 23, 21, 31, 41, 49, 57, 59 dB) | Swayne and Gallagher, AFRL-RH-WP-TR-2017-0019, table 3 | not used yet; a later "ear plugs" option |
| In a fast jet the two main cockpit noise sources are the airflow over the canopy and nose, which follows dynamic pressure, and the cockpit conditioning system, which is about constant with speed and height | NATO RTO-TR-HFM-147 (2010), section 3.1.1 | the airflow layer already follows q; the mix is not changed here |
| In the F-16A the conditioning system adds "a large increase in high frequency energy" and about 10 dBA overall | same, figure 3-2 | not used yet: our ECS layer is the faintest one, which this contradicts |

The attenuation figures were read from the reports' text through a fetch
tool (DTIC cannot be reached from the cloud build machines); check them
against the PDFs before relying on a single decibel.

Still without a source: every layer level and the balance between layers,
the cockpit noise spectrum (HFM-147 figures 3-1 and 3-2 are plots to read
off), and the engine tones (no public F110 fan or compressor blade counts
or rotor speeds were found, so blade-passing frequencies cannot be computed).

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
