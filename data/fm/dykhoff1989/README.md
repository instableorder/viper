# F-16A/B flight control system data (Dykhoff 1989)

Source: S. M. Dykhoff, "Evaluation and analysis of the F-16B flight control
system", MS thesis, University of Tennessee Space Institute, 1989,
https://trace.tennessee.edu/bitstreams/ec878657-7e88-4756-9bb9-1f430c687e37/download
(138 pages). An openly published academic work; only facts (numbers, gains,
schedules, signal flow) are taken from it, in our own words, with the page
for each value (source rule, CONTRIBUTING.md). Pages in the CSV files are the
printed page numbers; the PDF page is the printed page plus 10.

The main source is appendix A figure 5, the flight control functional block
diagram (printed page 102, PDF page 112). The scan is 1 bit at 300 dpi and
small labels are hard to read. Each value carries a status:

* `figure`: read from the diagram and consistent with the plot scale or a
  second source;
* `review`: best reading of a weak label, to be checked against a better copy;
* `published`: stated in the text or a table.

Readings were cross-checked three ways: against the plot scales, against the
standby gain table in the same figure (the value of each schedule at 1400 psf
and at 180 psf), and against NASA TP-1538 figures 62-65, which show an earlier
version of the same control system (`data/fm/tp1538/flcs_*.csv`).

## Gain sets (table III, printed page 12)

* Cruise gains: gear handle UP and alternate flaps NORM and air refuel door
  CLOSED.
* Slow-flight gains: gear handle DOWN or alternate flaps EXTEND or air refuel
  door OPEN (note A of the diagram).
* Note B (flap command, static stability gain): gear handle DOWN or alternate
  flaps EXTEND.
* Note C (ground): weight on the main gear.

## Pitch path, as read from the diagram

1. Stick force (lb) through a 60 rad/s lag, the 1.75 lb breakout and the
   command gradient (`flcs_pitch_gradient.csv`), plus trim (+-2.4 g).
2. Command limits: positive 8 g; negative from schedule F1 with cruise gains,
   fixed -4 g with slow-flight gains. The manual pitch override removes the
   negative limit.
3. Gain 1.0 in the air, 2.0 with weight on the main gear, then the lag
   8.3/(s+8.3). The command enters the error sum with a minus sign.
4. Feedback, cruise gains: normal load factor (lag 50 rad/s) minus 1 g, plus
   0.334 times the washed-out pitch rate s/(s+1), plus the lower
   angle-of-attack limiter 0.322 (alpha + 0.7 F12 q_washed - 15.8) when
   positive. This sum is multiplied by a fader that is 1 with cruise gains.
5. Feedback, slow-flight gains: 0.5 times the pitch rate (not washed out) plus
   0.105 times (alpha - 10 deg) when positive, multiplied by (1 - fader).
   So the stick commands pitch rate, 2 deg/s per g of command, below 10 deg
   angle of attack, and a blend of pitch rate and angle of attack above.
6. The fader is the switch of note A (1 or 0) behind the lag 1/(8s+1).
7. Items 4 and 5 are summed and pass (3s+12)/(s+12).
8. Upper angle-of-attack limiter, unity gain: alpha + 0.7 F12 q_washed -
   (13.9 + 6.8 fader), when positive, added to the error. (Roll-rate and
   stores-category terms also enter here; not transcribed.)
9. Error times a gain and schedule F3, then proportional plus integral: 5/s
   integrator. With weight on the main gear the integrator output is fed back
   with gain -0.5 (it becomes the lag 5/(s+2.5)).
10. Static stability: alpha times (schedule F2, plus 0.5 under note B) is added
    to the tail command.

A switch next to item 4 selects the faded or the unfaded cruise feedback; its
label is not readable. Viper assumes the faded signal with the gear handle
down.

## Flap commands

* Trailing-edge flaps: schedule F11 under note B, else zero; plus schedule F9
  (transonic, 2 deg trailing edge up); rate limit 0.625 x 8 = 5 deg/s. A
  "1.5 deg" bias label at the same sum is not understood and not used.
* Leading-edge flap limits: table X (printed page 23), in `flcs_constants.csv`.
* Leading-edge flap schedule: appendix A figure 7 (printed page 104), in
  `flcs_lef_part1.csv` and `flcs_lef_part2.csv`. The command is the more
  positive of two straight lines in angle of attack: part 1, one line per
  Mach number (0.6, 0.8, 0.99; slope 1.38 as in NASA TP-1538), and part 2,
  one steeper line per altitude (sea level to 22,000 ft; slope 2.52). The
  lines were fitted to the line pixels of the 300 dpi page image after the
  grid was calibrated and the shear of the scan removed (vertical grid lines
  lean 1.2 deg, horizontal ones 0.45 deg). Part 1 gives less flap than the
  TP-1538 formula at the same Mach number (2.2 deg less at Mach 0.8); part 2
  is not in TP-1538 and gives more flap at low altitude and high angle of
  attack (24 against 18 deg at 12 deg angle of attack at sea level).

* Roll axis: the stick gradient of table VII (`flcs_roll_gradient.csv`) and
  the roll command limit of the diagram (`roll_limit_*` in
  `flcs_constants.csv`): 324 deg/s less three reductions (impact pressure
  under 219.3 lb/ft2 x 0.55, angle of attack over 15 deg x 4, tail command
  over 4.2 deg trailing edge down x 4; the sum limited to 244), 167 deg/s
  with the slow-flight gains. The diagram and the text differ on two numbers:
  the text gives "170 KT" for the airspeed term (98 lb/ft2) and "5 degrees"
  for the tail term. The diagram readings are used and marked `review`. The
  rest of the roll path on the diagram is the one of NASA TP-1538 figure 64.
  The 136 deg/s of the stores switch (CAT III) waits for the stores step.
* Flaperon limits of table VI (20 deg down, 23 deg up) and the rudder pedal
  fade from 14 to 26 deg angle of attack (text printed page 19). The pedal
  gradient printed as "3.2 degrees/lb" cannot be right against the 110 lb
  pedal force of table I and is not used.

## Flight-test anchors in the thesis (used by the unit tests)

* Printed page 39-40: gear down, trimmed at 135 KIAS / 11 deg angle of attack;
  neutral static stability above 135 KIAS, and 14 lb of aft stick to hold
  110 KIAS / 18 deg.
* Printed page 36-37: after a 15 KIAS deceleration from that trim and control
  release the nose drops smoothly and the jet settles faster than trim with
  the angle of attack below 10 deg, with no return to the trim speed.
* Table XVI, printed page 41: 15.3 to 17.8 lb/g pull at 135 KIAS gear down.
* Table XXIII, printed page 58: time to roll 360 deg with full stick in
  cruise configuration (2.3 s at 510 KIAS, 1.8 s at 400, 2.2 s at 250, 5.2 s
  at 140, 6.0 s at 125, all at 15,000 ft; 2.1 s at 255 KIAS and 41,000 ft),
  and printed page 60: 1.0 to 1.1 s to 30 deg of bank gear down at 140 KIAS.
  These are rows of `tests/fm/validation/anchors.csv`.

## What Viper uses

`engine/fm/src/f16_flcs.cpp` keeps the structure, filters and stick gradient
of the gear-up law of NASA TP-1538 (the diagram of this thesis has the same
ones) and takes the gain schedules and limiter thresholds from this
directory: F1, F2 (the angle-of-attack feedback, 0.5 up to Mach 0.8 and
falling to -1.0 by Mach 1.4; TP-1538 has a constant 0.5), F3 (its third
segment lowers the loop gain above 900 lb/ft2), F12 (0.3 in place of 0.4),
F7, F8 and F10 (differential tail 0.294 per flaperon degree, 0.370 above Mach
1.1; TP-1538 has a constant 0.25), all on impact pressure, and the limiter thresholds 15.8
and 20.7 deg (TP-1538: 15.0 and 20.4). The forward gain and the static gain
read as 1.26 and 0.84 are `review` and not used. It also uses the slow-flight feedback and limits, the fade,
the stick gradient (slow-flight law only; full stick is the force for
maximum command of table I, 25 lb aft and 17 lb forward), the ground gains, the flap
schedules F9 and F11 with the 5 deg/s rate, the leading-edge flap limits,
the roll stick gradient and roll command limit (in place of the TP-1538
gradient, `tp1538/flcs_roll_gradient.csv`, which is kept as a transcription),
the flaperon limits, the pedal fade and the leading-edge flap schedule of
figure 7 (in place of the TP-1538 formula; its lead filter on the angle of
attack stays).
F4-F6 (gun compensation) are transcribed only.

## Cross-check against NASA CR-172354

Table 7 of NASA CR-172354 (General Dynamics 1985, the F-16 decoupler pylon
design report, https://ntrs.nasa.gov/citations/19870000632, PDF page 81)
prints the gains of the F-16A flight control system at sea level:

| Mach | F2 | F3 | F7 | F8 | F10 |
|---|---|---|---|---|---|
| 0.6 | 0.50 | 0.728 | 0.0934 | 0.50 | 0.25 |
| 0.9 | 0.322 | 0.3395 | 0.5446 | 0.50 | 0.25 |
| 1.2 | -0.536 | 0.0835 | 1.0 | 0.50 | 0.50 |

The schedules read from the thesis diagram give 0.50, 0.308, -0.545 (F2),
0.716, 0.337, 0.083 (F3), 0.094, 0.535, 1.0 (F7) and 0.50 (F8) at the same
points, so the break points read from the scan hold to about 0.015. The two
levels of F10 differ: the table has 0.25 and 0.50, the standard of the early
F-16A. The thesis diagram and the Block 25 digital diagram (Kassan 1987,
figure 3.4, N28) both carry 0.294 and 0.370, which the model uses. A unit
test compares F2, F3, F7 and F8 with the table.
