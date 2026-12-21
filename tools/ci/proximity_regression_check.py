#!/usr/bin/env python3
"""Proximity-fuze regression check (W11 P2).

Runs tests/weapons/proximity_regression.cpp: a grid of passes of one
proximity round by one target through the real path (sim::World, flat
Environment, MunitionSystem, FuzeSystem), and compares its CSV with the golden
one, value for value. The sim is deterministic per build and platform (DR-02),
so the expected difference is zero: any change to the closest-approach test,
arming, the delay, the burst point, the damage falloff or the weapon parser
shows up here. Same tolerance policy as the trajectory check: text, integers
and row structure must be identical; a number may differ by one unit in its
last printed digit (C-runtime rounding) and no more.

The grid (72 rows, ordered ratio, closing, aspect): pass distance as a
multiple of the 8 m trigger radius {0, .25, .5, .75, .9, 1.1, 1.5, 2} x
closing speed {300, 600, 1200} m/s x aspect {head_on, beam, tail}. Aspect is
the direction the target flies against the relative velocity of the round
(always due north): head_on it flies towards the round, tail away from it
along the same line, beam across it. The full definition is in the header of
the C++ file. The weapon is a scratch copy of test_round with a proximity
fuze and damage_scatter 0 (so the damage is a pure function of the
geometry); no shipped data is involved.

Columns:
    ratio, pass_m   pass distance as a multiple of the trigger radius, and in m
    closing         closing speed, m/s
    aspect          head_on | beam | tail
    outcome         none | proximity | direct   (the trigger decision)
    burst_m         burst point to target at the burst, m; -1 when none
    burst_ticks     the tick the round died on; 0 when none
    damage          Health taken from the target; 0 when none

The check also looks at an envelope that does not depend on the golden: the
72 rows are the grid, every number is finite, a row either has outcome none
with burst -1, ticks 0 and damage 0, or a burst distance in [0, 12) with a
positive tick and damage; ratios of 0.9 or less trigger, 1.1 or more do not;
only a ratio-0 pass can be a direct hit (not every one is: a slow round's
delay can burst before it reaches the 1.5 m direct-hit sphere); the damage never
increases with the pass distance within one (closing, aspect) and outcome.

Accept an intended change by recording a new golden:
    python3 tools/ci/proximity_regression_check.py \\
        --run build/<preset>/tests/viper_proximity_regression \\
        --golden tests/weapons/golden/proximity.csv --record
and commit the new file with the change that caused it. The golden is
recorded on Linux clang and shared by the golden platforms; GCC builds only
check the envelope and run-to-run repeatability (--no-golden).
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

RATIOS = ("0.00", "0.25", "0.50", "0.75", "0.90", "1.10", "1.50", "2.00")
CLOSINGS = ("300", "600", "1200")
ASPECTS = ("head_on", "beam", "tail")
HEADER = ["ratio", "pass_m", "closing", "aspect", "outcome", "burst_m", "burst_ticks", "damage"]
TEXT_COLUMNS = ("aspect", "outcome", "burst_ticks", "ratio", "closing")  # compared as text
DAMAGE_RADIUS = 12.0


def read(path: Path) -> tuple[list[str], list[list[str]]]:
    with path.open(newline="", encoding="ascii") as f:
        rows = list(csv.reader(f))
    if not rows:
        sys.exit(f"FAIL: {path} is empty")
    return rows[0], rows[1:]


def envelope(header: list[str], rows: list[list[str]]) -> list[str]:
    errs: list[str] = []
    if header != HEADER:
        return [f"columns {header}, expected {HEADER}"]
    want = [(r, c, a) for r in RATIOS for c in CLOSINGS for a in ASPECTS]
    if [(r[0], r[2], r[3]) for r in rows] != want:
        return ["the rows are not the 72-row grid in order (ratio, closing, aspect)"]
    col = {name: i for i, name in enumerate(header)}
    prev_damage: dict[tuple[str, str, str], float] = {}
    for r in rows:
        where = f"ratio {r[0]} closing {r[2]} {r[3]}"
        for name in ("pass_m", "burst_m", "damage"):
            if not math.isfinite(float(r[col[name]])):
                errs.append(f"{where}: {name} is not finite")
        ratio = float(r[0])
        outcome = r[col["outcome"]]
        burst, ticks, damage = float(r[col["burst_m"]]), int(r[col["burst_ticks"]]), float(r[col["damage"]])
        if outcome not in ("none", "proximity", "direct"):
            errs.append(f"{where}: outcome {outcome}")
        elif outcome == "none":
            if burst != -1.0 or ticks != 0 or damage != 0.0:
                errs.append(f"{where}: outcome none with a burst, tick or damage")
        else:
            if not 0.0 <= burst < DAMAGE_RADIUS or ticks <= 0 or damage <= 0.0:
                errs.append(f"{where}: {outcome} with burst {burst}, tick {ticks}, damage {damage}")
        if ratio <= 0.9 and outcome == "none":
            errs.append(f"{where}: a pass inside the trigger radius did not burst")
        if ratio >= 1.1 and outcome != "none":
            errs.append(f"{where}: a pass outside the trigger radius burst")
        if outcome == "direct" and ratio != 0.0:
            errs.append(f"{where}: a direct hit off the line of flight")
        key = (r[2], r[3], outcome)
        if outcome == "proximity":
            if key in prev_damage and damage > prev_damage[key] + 1e-9:
                errs.append(f"{where}: damage rose with the pass distance")
            prev_damage[key] = damage
        if len(errs) > 20:
            errs.append("...")
            break
    return errs


def last_digit(text: str) -> float:
    """One unit in the last printed digit, with a little slack (see the
    trajectory check: the C runtimes round a half-way value differently)."""
    decimals = len(text.split(".", 1)[1]) if "." in text else 0
    return 1.01 * 10.0 ** -decimals


def compare(header: list[str], got: list[list[str]], golden_header: list[str], want: list[list[str]]) -> list[str]:
    if header != golden_header:
        return [f"columns changed: {header} vs golden {golden_header}"]
    errs = []
    if len(got) != len(want):
        errs.append(f"{len(got)} rows vs {len(want)} in the golden")
    first = None
    worst: dict[str, tuple[float, str]] = {}
    for g, w in zip(got, want):
        if g == w:
            continue
        where = f"ratio {g[0]} closing {g[2]} {g[3]}"
        for name, a, b in zip(header, g, w):
            if a == b:
                continue
            if name in TEXT_COLUMNS:
                d = math.inf
            else:
                d = abs(float(a) - float(b))
                if d <= last_digit(b):
                    continue  # C-runtime rounding
            if first is None:
                first = f"first difference at {where}: {name} = {a} (golden {b})"
            if d > worst.get(name, (-1.0, ""))[0]:
                worst[name] = (d, where)
    if first:
        errs.append(first)
        for name in header:
            if name in worst:
                d, where = worst[name]
                errs.append(f"  max |diff| {name:11s} {d:.6g} at {where}" if math.isfinite(d) else f"  {name} differs (first at {where})")
    return errs


def main() -> int:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--run", required=True, help="viper_proximity_regression executable")
    p.add_argument("--golden", required=True, type=Path, help="golden CSV")
    p.add_argument("--no-golden", action="store_true", help="only check the envelope and run-to-run repeatability")
    p.add_argument("--record", action="store_true", help="write the golden instead of comparing")
    p.add_argument("--keep", type=Path, help="copy the produced CSV to this file")
    args = p.parse_args()

    with tempfile.TemporaryDirectory() as tmp:
        out = Path(tmp) / "proximity.csv"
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
            print("FAIL: proximity envelope")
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
            print("FAIL: proximity grid differs from the golden")
            print("\n".join(errs))
            return 1
        print(f"PASS: grid matches the golden ({len(rows)} rows)")
        return 0


if __name__ == "__main__":
    sys.exit(main())
