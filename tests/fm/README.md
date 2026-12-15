# Flight-model tests (Phase 1 M3)

Two layers check the F-16 flight model in `engine/fm`:

* `tests/unit/test_fm.cpp`: the acceptance manoeuvres (trim, roll rate,
  9 g turn, AoA limit, approach, take-off, fuel/CG, determinism). Each test
  names the source of its reference value.
* `fm_regression.cpp`: a scripted 30-minute flight from Nellis, written as a
  1 Hz trace and compared value for value with `golden/trace.csv` by
  `tools/ci/fm_regression_check.py` (ctest `fm_regression`).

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
