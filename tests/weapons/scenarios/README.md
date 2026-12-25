# Weapons scenarios (W08 P1)

A scenario is one engagement, written as text: who fires, from where, at what,
when, and what the outcome should be. The runner
(`tests/weapons/scenario_runner.cpp`, built as `viper_wpn_scenario`) builds a
real `session::Session`, populates the shooter and targets, fires each shot
through `spawn_munition`, runs the sim headless, and reports the per-shot
outcome with the reason the logged state gives. CTest runs one test per
`.scn` file in this directory (globbed by `tests/CMakeLists.txt`, so adding a
scenario needs no CMake edit), the outcome-summary golden
(`golden/summary.csv`), and the two deliberately wrong expects in `verdict/`
(which must fail, naming their line).

    ./build/linux-clang/tests/viper_wpn_scenario tests/weapons/scenarios/test_round_head_on.scn
    ./build/linux-clang/tests/viper_wpn_scenario <file.scn> --verbose
    ./build/linux-clang/tests/viper_wpn_scenario <file.scn> --trace <file.csv>
    ./build/linux-clang/tests/viper_wpn_scenario <file.scn> --acmi <file.acmi>

Exit codes: 0 verdict pass, 1 verdict fail (a wrong `expect`, or seeds that
disagree), 2 the scenario does not parse or the run cannot be set up.

## The format

One statement per line, `#` starts a comment. Units are SI unless suffixed:
lengths `m`/`km`/`ft`/`nm` (bare numbers are metres), speeds `m/s` or `kt`
(bare numbers are m/s), angles degrees, times `s`. Sides are `blue`/`red`.

    seed <N>                  the world seed (default 1)
    seeds <N>                 run seeds 1..N; all must agree (1..10000)
    ground flat <height>      a flat plane at the given height
    ground theatre <name>     the baked theatre data/terrain/<name>
    date <YYYY-MM-DDTHH:MM>Z  the epoch (minute resolution)
    shooter jet|drone at <lat> <lon> <alt> hdg <deg> <speed> side <blue|red>
                              one per scenario; `site` shooters are W15
    target drone at bearing <deg> from shooter <dist> <alt> hdg <deg> <speed> side <blue|red>
    target drone at <lat> <lon> <alt> hdg <deg> <speed> side <blue|red>
    target bandit at bearing <deg> from shooter <dist> <alt> hdg <deg> <speed> side red [weave [period_s]]
    target bandit at <lat> <lon> <alt> hdg <deg> <speed> side red [weave [period_s]]
                              the L1 AI bandit (flight/bandit.hpp): the same
                              placement, the bandit's own flight model and AI;
                              its side is data-driven (always hostile). It flies
                              straight, or with the `weave [period_s]` suffix it
                              weaves — its heading oscillates ±30° around the
                              spawn heading, switching every half period — to
                              make it a harder target to hit
                              either drone form may end with `health <x>`
                              (the drone data's health otherwise)
    target emitter at bearing <deg> from shooter <dist> <alt> side <blue|red>
                              a stationary ground radar, what an
                              anti-radiation shot engages; switch it with
                              `emitter`
    target script <leg> ; <leg> ; ...
                              the last target's flight script (see below)
    shooter script <leg> ; <leg> ; ...
                              a drone shooter's flight script
    shoot <weapon> at t=<s> from shooter at target
    shoot <weapon> at edge <frac> from shooter at target
                              fire when t seconds have passed, or when the
                              shooter-target range falls to frac * r_max
    designate at t=<s> shooter target <track|illuminate|off>
                              scripted shooter designation (W13 P2): writes
                              world::Emitter / world::Designation directly
                              on the shooter (TrackRadar, power 1, the jet
                              radar's gimbal limit) before the step that processes t, so that step sees it; the
                              designation's point_ecef follows the most
                              recently declared target while active.
                              `illuminate` is what a semi-active seeker
                              needs; `track` feeds midcourse support.
                              Combining `designate` with a jet radar shot is
                              rejected: the real radar overwrites the
                              scripted designation
    emitter at t=<s> target <on|off>
                              scripted target-side radar emitter (W13 P2):
                              a TrackRadar (power 1, beam 0.5 rad) on the
                              most recently declared target, on or off from
                              the step processing t. What an anti-radiation
                              seeker homes on
    expect hit|miss [memory] [reason <a>|<b>|...] [margin miss|closure|drift|silence<op><N>[,...]]
                              one per shot, pairing in order; <op> is >, >=, <
                              or <=. `memory` requires the seeker to have
                              entered Memory and re-acquired Track. `closure`
                              is the launcher's lowest velocity along its line
                              to the target over its speed while the seeker was
                              in Search - the
                              midcourse window, when support mattered: 1
                              straight at it, 0.5 at 60 degrees off (the jet
                              radar's gimbal). `silence` is the longest gap
                              (s) between support refreshes of
                              `last_support_tick` while the seeker was still
                              in Search: 0.5 s while
                              supported, so a bound above that proves the
                              updates stopped. `drift` is the miss distance
                              over the seed's inertial-drift displacement
                              projected perpendicular to the munition's
                              velocity at the closest approach (the anti-
                              radiation Memory model, W13 P3)

`at edge` uses the weapon's launch-zone envelope at tick 0 (`wp::launch_zone`),
not a prediction for this target; an unguided weapon has no finite r_max and
the runner says so rather than guessing.

### Legs

A script is `;`-separated legs on the target drone (or the drone shooter). A
`for` time counts from the spawn, not from the previous leg's end, until a
trigger has fired; `until bearing` ends once the threat bears at least that
wide, so it cannot turn a drone back towards the threat:

    straight                  fly the leg's heading
    turn <n>g left|right      a coordinated bank of n g
    descend <alt>             wings level, dive (at most 45 degrees) to <alt>
                              above the ellipsoid and level off there; a
                              higher <alt> climbs. Needs a `for` long enough
                              to level off
    for <Ns>                  ... for that long (else until its end condition)
    until bearing <deg>       ... until the threat bears that wide (a munition
    until range <dist>        ... is within that range of the drone)
    at idle|mil|ab            fly the leg at a fixed throttle (0, 1, 2 of the
                              drone model); a fixed throttle becomes the hold
                              when the leg ends, so `straight at idle` sets the
                              drone's throttle for the legs after it
    dispense flare|chaff      one decoy, once, when the leg starts

A leg without `for`/`until` ends at once: the drone then *holds* — wings
level, 1 g, the previous throttle — until the next leg or a trigger fires.
For `straight` the observable result coincides (holding is straight), but
`turn 3g left` with no duration is skipped immediately, not flown forever —
give a turn a `for` or an `until`. Legs without `at` fly at the hold
throttle — the trim throttle at spawn if no leg named one; `at` is how a
scenario puts the target at idle or in afterburner (W12).

`on range <dist>` starts the leg when a munition comes within `dist`;
`until range <dist>` ends it when the threat is within `dist`. They are
opposite clauses — a trigger and an end condition — not the same thing.
These are the runtime leg-end conditions the W08 drone extension added
(`Drone::kVersion` 2); the physics is unchanged.

## Site scenarios (W15)

`ground ridge <height>` (site scenarios) is flat at `<height>` except an
east-west ridge 1200 m higher, north of the first site: ramps from 2 to
3 km and from 7 to 8 km.

A site fires itself: no `shooter` or `shoot` lines. Declare the site
and the drone targets by absolute coordinates, then one aggregate
`expect` for the engagement (a hit if any site round kills a target;
the reason of a miss from the first finished round):

    site <type> at <lat> <lon> <alt> side <blue|red> [emission <normal|silent>]
    duration <s>            run this long (default 120 s); the run also
                            ends 10 s after every site round is done
    site_hook at t=<s> <silent|normal|kill|deplete>
                            first site: order silent/normal, kill
                            (Health to 0 and dead), or deplete ready
                            rounds (stored rounds stay for the reload)

A site engagement with no round fired is a miss with reason
`unfired` (silent, depleted or never engaged). `duration` and
`site_hook` apply to site scenarios only.

### The jet as defender (W15)

    target jet at <lat> <lon> <alt> hdg <deg> <speed> side blue [health <x>]

The real jet (`flight::Flight`, trimmed in the air) as a target, flown by the
runner's scripted pilot (`tests/weapons/jet_pilot.hpp`) through the stick,
throttle and dispense commands the HOTAS sends. Flat ground only, one jet per
scenario; its side is data-driven, and so is its health (100, which outlasts
any one burst: give `health <x>` for a row that should kill). Without a script
it holds its spawn heading, altitude and trim throttle. `target script` takes
jet legs, not drone legs:

    [on range<<dist>] hold|heading <deg>|bearing <deg>
        [altitude <alt>] [dispense flare|chaff [every <s>]] [for <Ns>]

`bearing <deg>` keeps the threat (the nearest live round, else the site or
shooter) that far off the nose, on whichever side is the shorter turn when the
leg starts: 90 is the beam, 180 drags. `altitude` is above the ellipsoid and
stays commanded in later legs. `dispense` drops once at the leg start, or
repeats `every <s>` while the leg runs. A leg after another needs an
`on range` trigger, or a `for` on the leg before it.

## The verdict

Per shot the runner reports `outcome` (hit/miss), `miss_distance` (the closest
approach of the segment walk over the logged positions), `reason`,
`speed_at_end` and `g_available_at_end` (at the closest approach),
`lock_time` (ticks the seeker sat in Track, for guided weapons) and
`target_speed_loss`. A shot is a **hit** when the target's Health is dead and
this shot's burst is in the damage log; a drone that died on its own (crashed,
flew out of fuel) is a miss.

The reason is derived from state the sim already logs, plus the munition's
`MunitionDebug` counters (W08 P4) — never guessed. The derivation is one
implementation in `tests/weapons/reason_engine.hpp`; the table is in derivation
order (the precedence is pinned by `tests/unit/test_reason.cpp`):

| reason        | means                                                       |
|---------------|-------------------------------------------------------------|
| `none`        | a hit: no miss to explain                                    |
| `slow`        | the munition's own end condition: it went below min_speed    |
| `lost_target` | the munition lost the target (end condition). Refined by the debug component's lock-loss cause when present: the seeker's recorded `kFov` reads as `fov`, its `kMasked` as `masked`, its `kSun` as `sun`; `kSignal` refines nothing (it does not say which weakness lost the lock) and `kNone`, or an absent component, leaves the raw name |
| `fov`         | the target left the seeker's field of view (lost-target end, cause `kFov`) |
| `masked`      | terrain broke the line of sight (lost-target end, cause `kMasked`) |
| `sun`         | the sun's pull dragged the head off the target (lost-target end, cause `kSun`) |
| `decoy`       | a decoy was the strongest contributor when the track was lost (lost-target end, cause `kDecoy`) |
| `notch`       | the target notched the radar seeker (lost-target end, cause `kNotch`) |
| `support_lost` | the semi-active illumination stopped (lost-target end, cause `kSupportLost`) |
| `range`       | the radar seeker never detected the target (lost-target end, cause `kRange`) |
| `dud`         | the munition was a dud (end condition)                       |
| `steps`       | the munition ran out of steps (end condition)                |
| `overload`    | the round wanted more g than the airframe had for longer than the threshold (the debug component's saturated-g ticks, at or above one second in total at 400 Hz — the runner's `kOverloadSaturatedTicks`; never for an in-air fuze) |
| `energy`      | the range never fell (it never closed), or it was too slow at the closest approach (< 100 m/s, the runner's constant) |
| `ground`      | it hit the ground (impact event, or the ground end condition) |
| `timeout`     | max_flight_time ran out in the air                           |
| `fuze`        | it fuze-detonated in the air and the target survived (reported as `fuze` even if g saturated, never `overload`) |
| `unfinished`  | the round was still flying when the tick cap hit             |

The raw ends (`lost_target`, `dud`, `steps`) come before the heuristics (P1
review W4: a lost-target or dud round that never closed is reported as itself,
not folded into energy); `overload` comes before `energy` (the counters are the
sharper diagnosis of an energy-family miss), except that an in-air fuze
reports `fuze`, not `overload` (the round reached its fuze; g was not what
failed). An `expect` naming a reason the
runner cannot derive at all gets a note and the closest derivable reason; the
verdict is still evaluated against what was derived.

The per-tick debug component the plan asked for (W08 P4: `MunitionDebug`,
world::component 38 — saturated-g ticks, minimum closing speed, lock-loss
cause) is what the runner derives `overload` and the lost-target refinements
from. A munition of an older save carries no component and derives exactly as
it did before.

## Telemetry

`--trace <file>` writes the every-10-ticks flyout dump (the plan's "every 10
ticks": one CSV row per multiple-of-10 tick and live munition; the columns and
units are in `tests/weapons/trace_engine.hpp`).
`--acmi <file>` writes the engagement as a Tacview ACMI file: one jet-less
sample at 10 Hz, one object per published entity (type and colour by kind and
side; for the round, Speed/Mach/G and, for a seeker round, SeekerState and
TargetId), the round's first object line its launch and its removal its fuzing.
Both flags cover the first seed's run.

## Seeds

`seeds N` runs seeds 1..N and requires every seed to agree: the same outcome
and reason per shot, and the same verdict. It verifies that the result is
robust across the seeded RNG: a scenario whose outcome flips between seeds is
marginal (it passes by luck of the draw). The exact miss distance is not
compared — it may legitimately vary with the seeded noise (a guided round's
track noise comes from the per-seed stream); the `margin` verdicts bound it per
seed, and a disagreement message reports the spread. `test_round_head_on.scn`
is the acceptance case: an unguided round at a target that breaks away,
identical across 16 seeds.

## The golden

`golden/summary.csv` is the outcome summary of every scenario in this
directory (one row per scenario, seed and shot), compared byte-for-byte on the
golden platform (recorded on Linux clang). GCC builds only check
run-to-run repeatability (`--no-golden`), as for the fm and weapons traces.
Record a new golden after an intended change:

    python3 tools/ci/scenario_summary_check.py \
        --run build/linux-clang/tests/viper_wpn_scenario \
        --dir tests/weapons/scenarios \
        --golden tests/weapons/scenarios/golden/summary.csv --record

and commit the new file with the change that caused it. The `verdict/`
directory holds scenarios that are wrong on purpose (a wrong `expect`, a wrong
margin); every scenario here must pass, and those must fail naming their line
(`tools/ci/scenario_verdict_check.py`). They are not globbed into the per-file
tests on purpose.
