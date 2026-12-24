#!/usr/bin/env python3
"""Munition-dynamics regression check (W05 P3b, extended W14 P3).

Runs tests/weapons/weapons_regression.cpp: one trajectory per W14 family
(test_round at three altitudes, gravel_medium, beam_light and drift: one
release each) through the real path (sim::World, flat Environment,
WeaponLibrary, SeekerSystem, GuidanceSystem, MunitionSystem), and compares
the trace with the golden trace, value for value. The sim is deterministic
per build and platform (DR-02), so the expected difference is zero: any
change to the dynamics system, the integrator, the atmosphere or the
family data shows up here; only a difference of one in the last printed
digit, from C-runtime rounding, is accepted. On a mismatch the check
prints the first differing row and the largest difference per column,
which tells an intended change (a small, spread-out drift) from a broken
one.

The release: 36.6 N, 115.5 W over the flat plane at 0 m, velocity
horizontal (due east in the local frame); test_round at 1000, 5000 and
10000 m above ground (rounds 0, 1, 2) at 300 m/s, the other families at
1500 m at 250 m/s. All are Eject rounds, so they also start with 5 m/s
downward. The ballistic rounds have no motor, no guidance and no random
draws.

Trace columns (one CSV row per round per 0.1 s of sim time, plus one impact
row per round):
    family       test_round, gravel, beam or drift
    round        index within its family (0..2 for test_round, 0 otherwise)
    t            sim time in s since the release (the impact row is on the
                 400 Hz tick grid, not the 0.1 s one)
    phase        "flight", or "impact" for the row of the tick that ended the flight
    x_m,y_m,z_m  ECEF position, m
    alt_agl_m    height above the flat ground, m
    speed        airspeed, m/s (0 in the t=0 row: the system has not stepped yet;
                 in every row speed and Mach lag the position by one tick, as
                 step_body stores start-of-step air data — see the tool's header)
    mach         Mach number (likewise)

The check also looks at an envelope that does not depend on the golden: all
values finite; per (family, round) the time strictly increases, the 0.1 s
rows follow each other without a gap, the impact row comes within one step
of the last flight row, the height never increases after the release for
the ballistic families (test_round and gravel, with a downward start), speed
and Mach are 0 in the t=0 row and positive after it, the (family, round)
groups are exactly EXPECTED_GROUPS, and the round ends with exactly one
impact row, at or just below the ground.

Accept an intended change by recording a new golden:
    python3 tools/ci/weapons_regression_check.py \\
        --run build/<preset>/tests/viper_weapons_regression \\
        --golden tests/weapons/golden/trajectory.csv --record
and commit the new file with the change that caused it. The golden is
recorded on Linux clang and shared by the golden platforms; GCC builds only
check the envelope and run-to-run repeatability (--no-golden). CI uploads the
produced trace as an artifact, like the fm trace, so a golden can also be
taken from there; the check also keeps it in the build tree
(build/<preset>/weapons/trajectory-<platform>.csv).
"""
from __future__ import annotations

import argparse
import csv
import math
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

EXPECTED_GROUPS = {
    ("test_round", "0"),
    ("test_round", "1"),
    ("test_round", "2"),
    ("gravel", "0"),
    ("beam", "0"),
    ("drift", "0"),
}
TEXT_COLUMNS = ("family", "phase")
STEP = 0.1                # s between flight rows
IMPACT_BELOW_M = 5.0      # the impact row is at most this far below the ground (the golden shows -0.03 to -0.29 m)


def read(path: Path) -> tuple[list[str], list[list[str]]]:
    with path.open(newline="", encoding="ascii") as f:
        rows = list(csv.reader(f))
    if not rows:
        sys.exit(f"FAIL: {path} is empty")
    return rows[0], rows[1:]


def envelope(header: list[str], rows: list[list[str]]) -> list[str]:
    errs: list[str] = []
    col = {name: i for i, name in enumerate(header)}
    per_round: dict[tuple[str, str], list[list[str]]] = {}
    for r in rows:
        for name, i in col.items():
            if name not in TEXT_COLUMNS and not math.isfinite(float(r[i])):
                errs.append(f"round {r[col['family']]}/{r[col['round']]} t={r[col['t']]}: {name} is not finite")
        per_round.setdefault((r[col["family"]], r[col["round"]]), []).append(r)
    if set(per_round) != EXPECTED_GROUPS:
        errs.append(f"rounds {sorted(per_round)}, expected {sorted(EXPECTED_GROUPS)}")
    for (family, rid), rs in per_round.items():
        phases = [r[col["phase"]] for r in rs]
        if phases[-1] != "impact" or phases.count("impact") != 1:
            errs.append(f"round {family}/{rid}: must end with exactly one impact row")
        prev_t = prev_h = None
        for n, r in enumerate(rs):
            t, h = float(r[col["t"]]), float(r[col["alt_agl_m"]])
            if prev_t is not None:
                if t <= prev_t:
                    errs.append(f"round {family}/{rid}: time not increasing at t={t}")
                elif r[col["phase"]] == "flight" and abs(t - prev_t - STEP) > 1e-6:
                    errs.append(f"round {family}/{rid}: gap in the 0.1 s rows at t={t}")
                elif r[col["phase"]] == "impact" and t - prev_t > STEP + 1e-6:
                    errs.append(
                        f"round {family}/{rid}: impact row more than one step after the last "
                        f"flight row at t={t}")
                if family in ("test_round", "gravel") and h > prev_h + 1e-6:
                    errs.append(
                        f"round {family}/{rid}: height increased at t={t} ({prev_h:.3f} -> {h:.3f} m)")
            elif r[col["phase"]] != "flight" or t != 0.0:
                errs.append(f"round {family}/{rid}: must start with a flight row at t=0")
            speed, mach = float(r[col["speed"]]), float(r[col["mach"]])
            if t == 0.0:
                if speed != 0.0 or mach != 0.0:
                    errs.append(f"round {family}/{rid}: the t=0 row must show the release speed 0")
            elif speed <= 0.0 or mach <= 0.0:
                errs.append(f"round {family}/{rid}: speed or Mach not positive at t={t}")
            if r[col["phase"]] == "flight" and h < 0.0:
                errs.append(f"round {family}/{rid}: flight row below the ground at t={t}")
            if r[col["phase"]] == "impact" and not -IMPACT_BELOW_M < h < 0.0:
                errs.append(f"round {family}/{rid}: impact row at {h:.2f} m, expected just below the ground")
            prev_t, prev_h = t, h
        if len(errs) > 20:
            errs.append("...")
            break
    return errs


def last_digit(text: str) -> float:
    """One unit in the last printed digit, with a little slack.

    The C runtimes round a value that sits on a printed half-way point
    differently (glibc and the Windows UCRT disagreed on one value in 32,000
    in the fm trace), so the last printed digit may differ by one. A real
    change in the state does not stay inside one digit: the flight diverges.
    """
    decimals = len(text.split(".", 1)[1]) if "." in text else 0
    return 1.01 * 10.0 ** -decimals


def compare(header: list[str], got: list[list[str]], golden_header: list[str], want: list[list[str]]) -> list[str]:
    if header != golden_header:
        return [f"trace columns changed: {header} vs golden {golden_header}"]
    errs = []
    if len(got) != len(want):
        errs.append(f"{len(got)} rows vs {len(want)} in the golden")
    first = None
    worst: dict[str, tuple[float, str]] = {}
    for g, w in zip(got, want):
        if g == w:
            continue
        where = f"round {g[0]}/{g[1]} t={g[2]}"
        for name, a, b in zip(header, g, w):
            if a == b:
                continue
            if name in TEXT_COLUMNS or name == "round":
                d = math.inf
            else:
                d = abs(float(a) - float(b))
                if d <= last_digit(b):
                    continue  # C-runtime rounding, see last_digit()
            if first is None:
                first = f"first difference at {where}: {name} = {a} (golden {b})"
            if d > worst.get(name, (-1.0, ""))[0]:
                worst[name] = (d, where)
    if first:
        errs.append(first)
        for name in header:
            if name in worst:
                d, where = worst[name]
                errs.append(f"  max |diff| {name:9s} {d:.6g} at {where}" if math.isfinite(d) else f"  {name} differs (first at {where})")
    return errs


def main() -> int:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--run", required=True, help="viper_weapons_regression executable")
    p.add_argument("--golden", required=True, type=Path, help="golden trace CSV")
    p.add_argument("--no-golden", action="store_true", help="only check the envelope and run-to-run repeatability")
    p.add_argument("--record", action="store_true", help="write the golden instead of comparing")
    p.add_argument("--keep", type=Path, help="copy the produced trace to this file")
    args = p.parse_args()

    with tempfile.TemporaryDirectory() as tmp:
        out = Path(tmp) / "trace.csv"
        proc = subprocess.run([args.run, str(out)], capture_output=True, text=True)
        if proc.returncode != 0:
            sys.exit(f"FAIL: {args.run} exited with {proc.returncode}\n{proc.stdout}{proc.stderr}")
        print(proc.stdout.strip())
        if args.keep:
            args.keep.parent.mkdir(parents=True, exist_ok=True)
            shutil.copyfile(out, args.keep)
        header, rows = read(out)

        errs = envelope(header, rows)
        if errs:
            print("FAIL: trajectory envelope")
            print("\n".join("  " + e for e in errs))
            return 1

        if args.record:
            args.golden.parent.mkdir(parents=True, exist_ok=True)
            shutil.copyfile(out, args.golden)
            print(f"recorded golden {args.golden} ({len(rows)} rows)")
            return 0

        if args.no_golden:
            again = Path(tmp) / "again.csv"
            subprocess.run([args.run, str(again)], check=True, capture_output=True)
            if again.read_bytes() != out.read_bytes():
                print("FAIL: two runs of the same build differ")
                return 1
            print(f"PASS: envelope and repeatability ({len(rows)} rows, no golden for this build)")
            return 0

        if not args.golden.exists():
            print(f"FAIL: no golden at {args.golden}; record one with --record")
            return 1
        golden_header, want = read(args.golden)
        errs = compare(header, rows, golden_header, want)
        if errs:
            print("FAIL: trace differs from the golden")
            print("\n".join(errs))
            return 1
        print(f"PASS: trace matches the golden ({len(rows)} rows)")
        return 0


if __name__ == "__main__":
    sys.exit(main())
