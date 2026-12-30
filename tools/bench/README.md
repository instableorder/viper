# tools/bench: reading what the renderer measured

`viper` writes its GPU times itself: rows of a bench or of a list of views, a line per frame, a
line every 5 s in each log (tests/bench/README.md, tests/render/README.md). `ab.py` and
`flight_report.py` read them through `viper_log.py`, so a number means the same wherever it is
quoted. Stdlib only.

| Tool | For |
| --- | --- |
| `update_results.py` | the tracked table of bench rows (tests/bench/README.md) |
| `ab.py` | what a change costs or saves: two or more programs in turn |
| `flight_report.py` | what a flight cost, and the flights as a series |

## A against B

One run before a change and one after it is not enough: now and then a run comes out a
millisecond or more slower with nothing in it to show that. `ab.py` runs the programs in turn,
several rounds, and says how far the rounds agree.

```sh
tools/bench/ab.py run out/four-steps --rounds 5 \
    --variant old=build/before/apps/viper --variant new=build/linux-clang/apps/viper \
    --views tests/render/skies.views --flights my.flights \
    -- --video-driver offscreen --no-sound --theatre ~/.cache/viper/out/nevada --two-eyes
```

- A variant is a program and the options only it gets, so one program can also be compared
  with itself under two settings: `--variant sharp="$VIPER" --variant soft="$VIPER --vr-sharp 0.7"`.
  The same program twice, with nothing changed, shows how far its own runs agree.
- What follows `--` goes to every run. `--two-eyes` gives the headset's size without a headset.
- `--views` is a list for `viper --views`. A line of `--flights` is a name and the options of
  one flight: `climb --utc 2026-07-14T22:20 --air 36.8,-115.5,12000,310,480 --seconds 20`. A
  flight is flown with the sim running, so it also has the work a paused bench leaves out
  (tests/bench/README.md), and its first 300 frames do not count.
- Each round begins with another program, so none always runs on a warmer card.
- `--launcher COMMAND` goes in front of every command: the wrapper that keeps a run off the
  card while the owner flies, and lets one run at a time.
- The folder must be new, and holds all of it: the commands and how many rounds are complete
  (`ab.json`), the lists, each round's rows, pictures and logs, and the report (`report.txt`).
  Name the folder where you quote a number. For the pictures of two programs:
  `tests/render/compare_views.py out/four-steps/old/1 out/four-steps/new/1`.
- A run that fails, or is stopped, stops all of it. `ab.py report FOLDER` then reads the rounds
  that every program finished; to go on, start again in a new folder.

The report, here of eight rounds of thirteen views (shortened):

```
whole frame, ms; 8 rounds (1 4 5 6 7 8 9 10)
rounds not in every program and left out: 2

                      base         b4   differs      +-
own1                  6.41       5.86     -0.55    0.07  faster
h16500                5.42       5.24     -0.18    0.13  faster
above                 4.30       4.04     -0.26    0.06  faster
nmar                  5.27       4.72     -0.56    0.72  unsteady: rounds 63 % apart, not counted
all steady ones                           -0.36    0.03  10 faster, 0 slower, 0 unclear of 10
by pass, median ms, mean of the steady ones (those that moved by 0.02 or more):
  clouds far          -0.32    0.02
  clouds shared       -0.05    0.00
  clouds upsample     +0.02    0.01
```

- **differs** is the mean over the rounds of the second program less the first, in the same
  round. **+-** is the range around it in which the true difference lies 19 times out of 20,
  from how much the rounds disagree: with -0.55 and 0.07 it is between -0.62 and -0.48. Where
  the range reaches across 0 nothing is said: more rounds narrow it. Two rounds give a very
  wide range, one round none: run three at least.
- **all steady ones** is the line to quote. Each view's own "faster" or "slower" is wrong once
  in 20 when nothing has changed, so among many views one is, now and then.
- **unsteady**: the frame time of that view differed by more than 15 % between rounds of the
  same program (`--unsteady`). Such a view is left out of the sums. In `nmar` above three of
  eight rounds were up to 2.9 ms slower than the others.
- `ab.py report FOLDER` prints the report again, or another one: `--passes 'clouds*'` or
  `--passes 'scene,resolve'` for the median of those passes, `--base NAME` for another program
  than the first, `--stat p99` for the slowest hundredth of the frames instead of the median.
  That last one is for flights: of a view it is the slowest of its 60 frames.

Runs that were made some other way can be read too, each path one round:

```sh
tools/bench/ab.py report --runs 'old=results/old-*' --runs 'new=results/new-*'
```

A path is a folder with a `rows.jsonl`, or the log of one flight. If every path has a last
number of its own and the programs share some of them, those are the rounds (`old-3` goes with
`new-3`); else the paths in their order are. The report begins with which it was.

## After a flight

```sh
tools/bench/flight_report.py ~/.local/state/viper/logs/viper-20261230-024512.log --list flights.jsonl
```

For each log it prints the header (headset, rate, whether the desktop window was on, the
settings and when they changed) and then:

- **GPU time** of the whole frame and of the scene, the clouds, the city's own passes and the
  rest: typical, the value nine looks in ten are under, the most; the heaviest moment and its
  largest passes; the longest single passes.
- **Frame rate** in a headset: how many windows of 5 s held its rate, how many frames were
  missed, and each drop to a lower rate that the log notes, with the GPU time as it dropped.
- **Minute by minute**, to find the stretch that was heavy.

Three things to know when reading it:

- A log has a *look* at the GPU every 5 s: each pass's smoothed time just then, not the mean
  of the 5 s, and not every frame. "Longest single passes" are true maxima of all frames.
- In a headset only the time counts in which it was worn (the session was focused): with the
  headset off a frame takes about a millisecond.
- The first 15 s of the program, and after each time the headset is put on, do not count
  (`--after`): things load, and the runtime changes its rate. Where a log does not say the
  headset's rate, give `--hz 75`.

The log also has a `seen:` line after each look and each late frame: the options that show what the
pilot saw just then (place, head, time, sky). Give them to `viper` with the flight's theatre and
`--weather`, or put them in a `--views` list, to measure that very spot again.

**The flight recorder:** around each late headset frame, each mark (F10 or its button) and each F12
picture, `viper` writes every frame from 3 s before to 1 s after it into `...-frames.jsonl` beside
the log: all passes, the periods missed, and the view. The report lists each such stretch with
what grew before the first late frame, and the heaviest frame's view. It stops after 20,000 frames.

`--list FILE` keeps one line per flight and prints all flights as a table, oldest first: the
series to see a change in. A log read again replaces its line; `--list FILE` alone prints the
table. A log does not say which commit its program was built from: note it with the flight.

## Tests

`python3 -I tools/bench/test_viper_log.py`, `test_ab.py`, `test_flight_report.py`,
`test_update_results.py`; `tools/local/check.sh lint` and CI run them. `test_ab.py` stands a small
script in for `viper`, so it needs no graphics card.
