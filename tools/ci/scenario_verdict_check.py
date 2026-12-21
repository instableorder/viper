#!/usr/bin/env python3
"""Scenario verdict check (W08 P1).

Runs the scenario runner against a deliberately wrong scenario (a correct
engagement with a wrong `expect` line) and checks that the runner FAILS it
cleanly: a non-zero exit code, and a message naming the scenario line that
failed (the plan's acceptance: "a deliberately wrong `expect` fails with a
message naming the line"). A runner that crashed (exit 2, no verdict line) or
that passed a wrong expect both fail this check.

Accept: the scenario under verdict/ is wrong on purpose — that is the test.
"""
from __future__ import annotations

import argparse
import re
import subprocess
import sys
from pathlib import Path


def main() -> int:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--run", required=True, help="viper_wpn_scenario executable")
    p.add_argument("--scenario", required=True, type=Path, help="the wrong-expect .scn file")
    args = p.parse_args()

    proc = subprocess.run([args.run, str(args.scenario)], capture_output=True, text=True)
    output = proc.stdout + proc.stderr
    if proc.returncode == 0:
        print(f"FAIL: {args.scenario.name} should fail its expect, but the runner passed it")
        print(output)
        return 1
    if proc.returncode == 2:
        print(f"FAIL: {args.scenario.name} did not run (parse or setup error, exit 2)")
        print(output)
        return 1
    if not re.search(r"line \d+", output):
        print(f"FAIL: {args.scenario.name} failed without naming the scenario line")
        print(output)
        return 1
    if "FAIL" not in output:
        print(f"FAIL: {args.scenario.name} failed without a FAIL verdict")
        print(output)
        return 1
    print(f"PASS: {args.scenario.name} fails with the line named (exit {proc.returncode})")
    return 0


if __name__ == "__main__":
    sys.exit(main())
