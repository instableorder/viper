# game/sound

The F-16's cockpit sound, synthesised from the flight model's state (DR-31: no
recording is played). `cockpit_sound.hpp` lists the layers; in short:

| Layer | Driven by | What it is |
| --- | --- | --- |
| roar | engine power | broadband noise, low-passed, louder with power up to MIL |
| fan | engine speed (estimated from power) | the whine: 1750 Hz at idle, slides up with the fan, fades out from 83 % fan speed and is gone at full power; a clean tone in flight, with a breathy band around it standing still |
| core | engine speed | a hum, 610 Hz at idle to 880 Hz at full power |
| exhaust | engine power, Mach number | noise around 500 Hz, flickering in afterburner, left behind with speed; a thump at light-off |
| airflow | dynamic pressure | low-passed noise, amplitude proportional to q, brighter with airspeed |
| drag | gear position, speed brakes × q | low rumble |
| buffet | angle of attack past the buffet onset × q | low flickering rumble |
| ECS | engine power | air-conditioning hiss |
| runway | ground speed on the ground | rumble, a thump per slab joint (nose, then mains), touchdown |
| gear | gear position | hydraulic motor while moving, a clunk at each stop |
| seeker | rail seeker lock (W10b P4b) | a steady tone while the pre-launch seeker holds a lock — the self-contained `SeekerTone` piece, liftable on its own |

All but the seeker tone rings in the cockpit (six resonances, `resonance`
scales them) and then goes through the helmet. The two ears share the lows and
differ in the highs.

**The helmet slider** (top of the <kbd>F4</kbd> panel, `helmet` in the tuning) is
the player's choice. 0, the default, is the open cockpit as cockpit videos have
it. 1 is the measured attenuation of the HGU-55/P flight helmet, 11 dB in the
lows and up to 53 dB in the highs: the engine is quiet and dull, and avionics
tones, which are made inside the helmet, stand out. Between the two the
attenuation is scaled in dB.

**What is measured** from six public cockpit videos (titles below): the pitch of
the whine and the hum and how they move with power, where the whine disappears,
the noise's spectrum at ground idle, in the take-off roll and in fast flight, the
resonances, how much the wind adds at idle power, and how alike the two ears'
sound is. Rendered at the same three conditions the noise is within 2.5 dB (rms)
of the videos' spectra. Other tones sit at exact 32nds of the whine's pitch: it is
the 32 blades of the first fan stage passing, and so gives the fan's speed too
(8550 rpm at full power).

**What is estimated.** The videos' automatic gain hides loudness, so the levels
between flight conditions are estimates. Their airspeeds are unknown, so the
wind's level is too: it adds 4 dB (100-500 Hz) and 6 dB (700-1500 Hz) to ground idle
at 250 kt, where the videos have 2-10 dB and 4-13 dB at speeds that are not known.
Cameras take highs away, never add them, so the highs follow the brighter
videos. The engine model has one state, power P3 (0 idle, 50 MIL, 100 max AB),
and no spool speeds: engine speed is `(min(P3, 50) / 50) ^ rpm_curve` between
idle and MIL. When the model gains spool speeds, the tones should follow them.
The afterburner's step (about 2 dB), the runway's level, buffet onset, runway
slab spacing and the light-off thump are estimates.

**Sources.** Public material only (DR-39 source rules).

| What | Source | Used for |
| --- | --- | --- |
| Engine tones, noise, resonances | cockpit videos on YouTube, measured only: "Inside the F-16 Viper ǀ Extreme Demo Flight in Tough Conditions" (MV_36BW3YcA), "F-16 Demo Over South Beach" (2lAZ2fGXVkg), "F-16 Over the Shoulder Cockpit View" (nHotDPmAxmw), "Watch Over the Shoulder F-16 Demonstration Flight" (IY8BHSPhv90), "Pilot 100,000 Horsepower" (xljTO6ar04E), "ultra-low level flying from the cockpit of an F-16" (vRcepB16b5I) | the fan, core, roar, exhaust, airflow and ECS layers and the resonances. Where the first video's engine differs (the fan 13-19 % slower at the same core speed), the others are followed |
| HGU-55/P attenuation by octave band, 125 Hz to 8 kHz: 11, 11, 23, 33, 35, 45, 53 dB (microphone in the ear, helmet alone) | Gallagher and McKinley, AFRL-RH-WP-TR-2013-0015 (2013), table 5 | the helmet filter (`kHelmetAttenuationDb`), fitted within 1 dB |
| HGU-55/P and JHMCS attenuation by hearing threshold; the JHMCS is not significantly different from the HGU-55/P | same report, table 2; Gallagher and McKinley, AFRL-RH-WP-TR-2012-0174 (DTIC ADA582655), table 10 | cross-check; one curve serves both helmets |
| JHMCS with ear plugs under it (communication ear plugs: 23, 21, 31, 41, 49, 57, 59 dB) | Swayne and Gallagher, AFRL-RH-WP-TR-2017-0019, table 3 | not used yet; a later "ear plugs" option |
| In a fast jet the two main cockpit noise sources are the airflow over the canopy and nose, which follows dynamic pressure, and the cockpit conditioning system, which is about constant with speed and height | NATO RTO-TR-HFM-147 (2010), section 3.1.1 | the airflow layer follows q |
| In the F-16A the conditioning system adds "a large increase in high frequency energy" and about 10 dBA overall | same, figure 3-2 | not used: the videos have no such highs, though their cameras may have lost some |

The attenuation figures were read from the reports' text through a fetch
tool (DTIC cannot be reached from the cloud build machines); check them
against the PDFs before relying on a single decibel.

**Tuning.** In `viper`, <kbd>F4</kbd> opens the sound panel: volume and helmet,
the level of each layer, a bench (sliders for power, airspeed, alpha, gear, speed
brakes, on the ground) and every tuning value. *Save* writes
`<config dir>/cockpit_sound.txt` ("name = value" lines, only what differs from the
defaults), which `viper` reads at start and `viper_headless --sound-tuning FILE`
uses for offline renders.

**Listening without the game.**

```sh
viper_headless --sound-demo demo.wav                       # scripted 60 s flight
viper_headless --world flight --replay f.vrec --sound-out f.wav  # a recorded flight
```

The demo: idle on the runway, MIL then afterburner take-off roll, lift-off
at ~150 kt, gear up, 500 kt, speed brakes, a high-alpha pull, back to idle.
