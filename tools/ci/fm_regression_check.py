#!/usr/bin/env python3
"""Flight-model regression check (Phase 1 M3).

Runs the scripted 30-minute flight (tests/fm/fm_regression.cpp) and compares
its 1 Hz trace with the golden trace, value for value. The sim is
deterministic per build and platform (DR-02), so the expected difference is
zero: any change to the flight model, its data, the FLCS, the engine or the
integrator shows up here; only a difference of one in the last printed digit,
from C-runtime rounding, is accepted. On a mismatch the check prints the first differing
row and the largest difference per column, which tells an intended change
(a small, spread-out drift) from a broken one.

It also checks an envelope that does not depend on the golden: the flight
must reach its last phase, every value must be finite, the jet must stay
above the ground and inside its g and AoA limits.

Accept an intended change by recording a new golden:
    python3 tools/ci/fm_regression_check.py --run build/<preset>/tests/viper_fm_regression \\
        --golden tests/fm/golden/trace.csv --record
CI uploads the produced trace as an artifact, so a golden can also be taken
from there.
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

GROUND_M = 570.0          # Nellis field elevation used by the script
NZ_RANGE = (-3.0, 9.5)    # FLCS limits are -3 .. 9 g, with a little overshoot
ALPHA_MAX = 30.0          # FLCS alpha limit region (TP-1538 figure 62)
LAST_PHASE = "approach"


def read(path: Path) -> tuple[list[str], list[list[str]]]:
    with path.open(newline="", encoding="ascii") as f:
        rows = list(csv.reader(f))
    if not rows:
        sys.exit(f"FAIL: {path} is empty")
    return rows[0], rows[1:]


def envelope(header: list[str], rows: list[list[str]]) -> list[str]:
    errs = []
    col = {name: i for i, name in enumerate(header)}
    if len(rows) < 1800:
        errs.append(f"trace has {len(rows)} rows, expected 1801 (30 min at 1 Hz)")
    if rows and rows[-1][col["phase"]] != LAST_PHASE:
        errs.append(f"flight ended in phase '{rows[-1][col['phase']]}', expected '{LAST_PHASE}'")
    for r in rows:
        t = r[col["t"]]
        for name, i in col.items():
            if name == "phase":
                continue
            if not math.isfinite(float(r[i])):
                errs.append(f"t={t}: {name} is not finite")
        alt, nz, alpha = float(r[col["alt_m"]]), float(r[col["nz"]]), float(r[col["alpha"]])
        if alt < GROUND_M - 5.0:
            errs.append(f"t={t}: altitude {alt:.1f} m is below the field")
        if not NZ_RANGE[0] <= nz <= NZ_RANGE[1]:
            errs.append(f"t={t}: nz {nz:.2f} outside {NZ_RANGE}")
        if alpha > ALPHA_MAX:
            errs.append(f"t={t}: alpha {alpha:.1f} deg above {ALPHA_MAX}")
        if len(errs) > 20:
            errs.append("...")
            break
    return errs


def last_digit(text: str) -> float:
    """One unit in the last printed digit, with a little slack.

    The C runtimes round a value that sits on a printed half-way point
    differently (glibc and the Windows UCRT disagreed on one value in 32,000
    on 2026-12-15), so the last printed digit may differ by one. A real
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
        for name, a, b in zip(header, g, w):
            if a == b:
                continue
            if name == "phase":
                d = math.inf
            else:
                d = abs(float(a) - float(b))
                if d <= last_digit(b):
                    continue  # C-runtime rounding, see last_digit()
            if first is None:
                first = f"first difference at t={g[0]}: {name} = {a} (golden {b})"
            if d > worst.get(name, (-1.0, ""))[0]:
                worst[name] = (d, g[0])
    if first:
        errs.append(first)
        for name in header:
            if name in worst:
                d, t = worst[name]
                errs.append(f"  max |diff| {name:8s} {d:.6g} at t={t}" if math.isfinite(d) else f"  phase differs (first at t={t})")
    return errs


def main() -> int:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--run", required=True, help="viper_fm_regression executable")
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
            print("FAIL: flight envelope")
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
