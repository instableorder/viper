#!/usr/bin/env python3
"""Scenario summary golden check (W08 P1).

Runs the scenario runner over every .scn in a directory (the runner's
--summary mode: one CSV row per scenario, seed and shot — outcome, reason,
miss distance, lock time, target speed loss, verdict) and compares the result
with the golden summary, byte for byte. The sim is deterministic per build
and platform (DR-02), so on a golden platform the expected difference is
zero: any change to the runner, the scenario files or the sim shows up here.
On a mismatch the check prints the first differing row.

Accept an intended change by recording a new golden:
    python3 tools/ci/scenario_summary_check.py \\
        --run build/<preset>/tests/viper_wpn_scenario \\
        --dir tests/weapons/scenarios \\
        --golden tests/weapons/scenarios/golden/summary.csv --record
and commit the new file with the change that caused it. The golden is
recorded on Linux clang and shared by the golden platforms; GCC builds only
check run-to-run repeatability (--no-golden), as for the fm and weapons
traces. The produced summary is kept in the build tree
(build/<preset>/weapons/scenario-summary-<platform>.csv).
"""
from __future__ import annotations

import argparse
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path


def run_summary(binary: str, directory: Path, out: Path) -> None:
    proc = subprocess.run([binary, "--summary", str(out), "--dir", str(directory)],
                          capture_output=True, text=True)
    if proc.returncode != 0:
        sys.exit(f"FAIL: the scenario runner exited with {proc.returncode}\n"
                 f"{proc.stdout}{proc.stderr}")
    print(proc.stdout.strip())


def main() -> int:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--run", required=True, help="viper_wpn_scenario executable")
    p.add_argument("--dir", required=True, type=Path, help="the scenario directory")
    p.add_argument("--golden", required=True, type=Path, help="golden summary CSV")
    p.add_argument("--no-golden", action="store_true",
                   help="only check run-to-run repeatability")
    p.add_argument("--record", action="store_true", help="write the golden instead of comparing")
    p.add_argument("--keep", type=Path, help="copy the produced summary to this file")
    args = p.parse_args()

    with tempfile.TemporaryDirectory() as tmp:
        out = Path(tmp) / "summary.csv"
        run_summary(args.run, args.dir, out)
        if args.keep:
            args.keep.parent.mkdir(parents=True, exist_ok=True)
            shutil.copyfile(out, args.keep)

        if args.record:
            args.golden.parent.mkdir(parents=True, exist_ok=True)
            shutil.copyfile(out, args.golden)
            rows = sum(1 for _ in out.open()) - 1
            print(f"recorded golden {args.golden} ({rows} rows)")
            return 0

        if args.no_golden:
            again = Path(tmp) / "again.csv"
            run_summary(args.run, args.dir, again)
            if again.read_bytes() != out.read_bytes():
                print("FAIL: two runs of the same build differ")
                return 1
            rows = sum(1 for _ in out.open()) - 1
            print(f"PASS: repeatability ({rows} rows, no golden for this build)")
            return 0

        if not args.golden.exists():
            print(f"FAIL: no golden at {args.golden}; record one with --record")
            return 1
        got = out.read_text(encoding="ascii").splitlines()
        want = args.golden.read_text(encoding="ascii").splitlines()
        if got != want:
            print("FAIL: summary differs from the golden")
            for n, (g, w) in enumerate(zip(got, want)):
                if g != w:
                    print(f"  first difference at row {n}:")
                    print(f"    got:    {g}")
                    print(f"    golden: {w}")
                    break
            else:
                print(f"  {len(got)} rows vs {len(want)} in the golden")
            return 1
        print(f"PASS: summary matches the golden ({len(got) - 1} rows)")
        return 0


if __name__ == "__main__":
    sys.exit(main())
