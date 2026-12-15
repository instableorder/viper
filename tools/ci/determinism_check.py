#!/usr/bin/env python3
"""Determinism check for Viper (DR-02, Phase 1 M1).

1. Replays the same input file twice and requires identical state hashes at
   every hash point (every 1,000th tick by default).
2. Compares the hashes with the stored golden for this platform
   (tests/determinism/golden/<platform>.txt).
3. Runs each drift variant (a build with a deliberate float-order or FMA
   change) and requires that its hashes differ, which proves the check
   actually catches drift.

Record or refresh a golden after an intended change to the sim:
    python3 tools/ci/determinism_check.py ... --record
CI uploads the produced hashes as an artifact, so a golden for a platform you
cannot run locally can be taken from there.
"""
from __future__ import annotations

import argparse
import subprocess
import sys
import tempfile
from pathlib import Path


def run(exe: str, input_file: str, out_dir: Path, name: str) -> list[str]:
    out = out_dir / f"{name}.txt"
    proc = subprocess.run([exe, input_file, str(out)], capture_output=True, text=True)
    if proc.returncode != 0:
        sys.exit(f"FAIL: {exe} exited with {proc.returncode}\n{proc.stderr}")
    lines = out.read_text(encoding="ascii").splitlines()
    if not lines:
        sys.exit(f"FAIL: {exe} produced no hashes")
    return lines


def first_difference(a: list[str], b: list[str]) -> str | None:
    for la, lb in zip(a, b):
        if la != lb:
            return f"tick {la.split()[0]}: {la.split()[1]} vs {lb.split()[1]}"
    if len(a) != len(b):
        return f"different number of hash points ({len(a)} vs {len(b)})"
    return None


def main() -> int:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--replay", required=True, help="viper_det_replay executable")
    p.add_argument("--drift", action="append", default=[], help="drift variant executable (repeatable)")
    p.add_argument("--input", required=True, help="command input file")
    p.add_argument("--golden-dir", required=True, type=Path)
    p.add_argument("--platform", required=True, help="platform tag, e.g. Linux-clang-x86_64")
    p.add_argument("--no-golden", action="store_true", help="skip the golden comparison")
    p.add_argument("--record", action="store_true", help="write the golden instead of comparing")
    p.add_argument("--keep", type=Path, help="copy the produced hashes to this file")
    args = p.parse_args()

    with tempfile.TemporaryDirectory() as tmp:
        tmp_dir = Path(tmp)
        first = run(args.replay, args.input, tmp_dir, "run1")
        second = run(args.replay, args.input, tmp_dir, "run2")
        diff = first_difference(first, second)
        if diff:
            print(f"FAIL: two runs of the same input differ at {diff}")
            return 1
        print(f"PASS: two runs identical over {len(first)} hash points (last: {first[-1]})")

        if args.keep:
            args.keep.parent.mkdir(parents=True, exist_ok=True)
            args.keep.write_text("\n".join(first) + "\n", encoding="ascii")

        golden = args.golden_dir / f"{args.platform}.txt"
        if args.record:
            golden.write_text("\n".join(first) + "\n", encoding="ascii")
            print(f"RECORDED: {golden}")
        elif not args.no_golden:
            if not golden.exists():
                print(f"FAIL: no golden for platform {args.platform} at {golden}.")
                print("Record one with --record (or take it from the CI artifact). Hashes produced:")
                print("\n".join(first))
                return 1
            expected = golden.read_text(encoding="ascii").splitlines()
            diff = first_difference(expected, first)
            if diff:
                print(f"FAIL: hashes differ from golden {golden.name} at {diff}")
                print("If the sim changed on purpose, re-record the golden for every platform.")
                return 1
            print(f"PASS: matches golden {golden.name}")

        for i, exe in enumerate(args.drift):
            drifted = run(exe, args.input, tmp_dir, f"drift{i}")
            diff = first_difference(first, drifted)
            if diff is None:
                print(f"FAIL: drift variant {Path(exe).name} was NOT detected; the check is blind to it")
                return 1
            print(f"PASS: drift variant {Path(exe).name} detected at {diff}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
