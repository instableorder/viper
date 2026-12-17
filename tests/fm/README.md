# Flight-model tests (Phase 1 M3)

Three layers check the F-16 flight model in `engine/fm`:

* `tests/unit/test_fm.cpp`: the acceptance manoeuvres (trim, roll rate,
  9 g turn, AoA limit, approach, take-off, fuel/CG, determinism). Each test
  names the source of its reference value.
* `fm_regression.cpp`: a scripted 30-minute flight from Nellis, written as a
  1 Hz trace and compared value for value with `golden/trace.csv` by
  `tools/ci/fm_regression_check.py` (ctest `fm_regression`).

* `fm_validation.cpp`: the model against public numbers. Every row of
  `validation/anchors.csv` is a value from a public document with its source;
  the program measures the same quantity in the model (ctest `fm_validation`,
  report in `build/<preset>/fm/validation.md`).

The flight: take-off on 03L, climb to 6,000 m, cruise, a full aileron roll
each way, a 4 g and a 9 g turn, an afterburner climb to 9,000 m, a dash to
Mach 1.6, idle and speed-brake deceleration, descent, and a gear-down racetrack
at 11 deg AoA until the 30 minutes are up. `pilot.hpp` holds the scripted
pilot: small loops that move only the normalized stick, throttle and pedals.

## When the trace changes

The sim is deterministic per build and platform (DR-02), so the expected
difference is zero, except for one unit in the last printed digit: glibc and
the Windows C runtime can round a value on a printed half-way point
differently. The Linux clang, Linux GCC and Windows clang-cl traces were
bit-identical when the golden was recorded, so one golden serves all of them;
GCC still checks only itself, as for the determinism hashes.

If a change to the flight model, its data or the integrator is intended, look
at the reported differences, then record a new golden and commit it with the
change:

    cmake --build build/<preset> --target viper_fm_regression
    python3 tools/ci/fm_regression_check.py --run build/<preset>/tests/viper_fm_regression \
        --golden tests/fm/golden/trace.csv --record

The check also enforces an envelope that does not need the golden (flight
completes, all values finite, above the field, nz within -3..9.5, AoA at most
30 deg), so a recorded golden cannot hide a broken flight.

## Validation anchors

`validation/anchors.csv` has one row per public number. Its `class` says what
a miss means:

| class | meaning |
|-------|---------|
| `gate` | The model must be within `tolerance`, or the test fails. |
| `known_gap` | The model is known to miss. The test fails only if the error grows past `gap_limit`, or if the row starts to pass (then make it a `gate`). |
| `info` | Reported only: the source leaves a condition open (a weight, an angle of attack, installed against bare thrust), named in `note`. |

Rules for the file:

* A row needs a public source and its URL (the project's source rule: US
  Government works, public releases, openly published academic works).
* The tolerance says how well the source's condition can be set up in the
  model (weight, stores, altitude), not how well the model does.
* The model is never tuned to make a row pass. A miss stays a `known_gap`
  until a sourced effect explains it; `gap_limit` only stops it from growing
  unnoticed. When a change to the model moves a known gap, set `gap_limit`
  just above the new error in the same change.
* A new anchor needs a measurement of the same id in `fm_validation.cpp`;
  the program fails on a row without one and on a measurement without a row.

## Wind tunnel curves

`validation/tunnel.csv` lists public wind tunnel curves (lift, pitching moment
and drag, digitized from NASA figures into `data/fm/cr3053/` and
`data/fm/tp3355/`) with the Mach number, flap setting and moment reference of
each. `viper_fm_tunnel_report` (ctest `fm_tunnel_report`) evaluates the
aerodynamic model at the same condition and writes `build/<preset>/fm/tunnel.md`
with both side by side. The Mach drag tables (`mach_cx0.csv`, `mach_cdi.csv`) are a least-squares fit
of the model to these polars, written by `viper_fm_tunnel_report <tunnel.csv>
--write-drag` (repeat until a plain run passes); the test fails if the tables
in use differ from the fit. Otherwise it is report only and never fails on a difference: a
tunnel model is rigid, has no engine flow and runs at a low Reynolds number, so
it shows where the model's Mach trends stand, not a pass mark.
