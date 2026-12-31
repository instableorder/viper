#!/usr/bin/env python3
"""Scenario ACMI acceptance check (W08 P3c).

The plan's ACMI bullet (docs/plans/W08-scenarios-and-telemetry.md,
Acceptance): "The ACMI file of a two-drone, one-shot scenario loads in Tacview
with three objects (check by hand once; CI only checks it is written and
non-empty)." The manual half — loading it in Tacview — is a human check, done
by hand once. This is the CI-checkable half, and it is stronger than the
plan's floor, per the phase's tasking: the file must be

  * written and non-empty (the plan's floor),
  * carrying exactly three objects — the two drones and the round, by name
    (the plan's "three objects"),
  * with the round's munition properties (Speed, Mach, G) and, the round being
    unguided, no SeekerState/TargetId — the honest absence (a round with no
    seeker cannot show lock/lock-lost, and the file says so by not carrying
    the properties),
  * carrying the events implicitly, as the ACMI object lifecycle does (the
    format has no discrete event lines): the round launches mid-engagement —
    its first object line is later than the file's first sample, while the two
    drones are present from the first sample — and the round is removed by the
    end of the file (its fuzed/destroyed event), while the drones are not,
  * byte-identical across two runs of the scenario (DR-02: fixed cadence,
    sorted published list, no wall clock or RNG).

Runs the scenario runner (viper_wpn_scenario <scenario> --acmi <file>) the way
scenario_verdict_check.py runs it for the verdict check.
"""
from __future__ import annotations

import argparse
import re
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

OBJECT_RE = re.compile(r"^([0-9a-fA-F]+),T=")
REMOVE_RE = re.compile(r"^-([0-9a-fA-F]+)$")
MARKER_RE = re.compile(r"^#[0-9.]+$")


def run_runner(run: str, scenario: Path, out: Path) -> str | None:
    """Run the runner once with --acmi; return an error string, or None on
    a clean run that wrote a non-empty file."""
    proc = subprocess.run([run, str(scenario), "--acmi", str(out)],
                          capture_output=True, text=True)
    if proc.returncode != 0:
        return f"the runner failed (exit {proc.returncode}) on {scenario.name}"
    if not out.exists() or out.stat().st_size == 0:
        return f"{out.name} was not written or is empty"
    return None


def parse_acmi(path: Path):
    """Parse the ACMI file: the sample markers, the objects (id -> first
    sample index and property dict) and the removals (ids)."""
    objects: dict[str, dict] = {}
    removed: set[str] = set()
    markers = 0
    text = path.read_text(encoding="utf-8-sig")
    lines = text.splitlines()
    if not lines or lines[0] != "FileType=text/acmi/tacview":
        return None, None, None, "the file does not open with the ACMI header"
    for line in lines:
        if MARKER_RE.match(line):
            markers += 1
            continue
        m = REMOVE_RE.match(line)
        if m:
            removed.add(m.group(1).lower())
            continue
        m = OBJECT_RE.match(line)
        if m:
            oid = m.group(1).lower()
            if oid not in objects:
                objects[oid] = {"first_sample": markers, "props": {}}
            for kv in line.split(",", 1)[1].split(","):
                key, _, value = kv.partition("=")
                objects[oid]["props"][key] = value
    return objects, removed, markers, None


def main() -> int:
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--run", required=True, help="viper_wpn_scenario executable")
    p.add_argument("--scenario", required=True, type=Path,
                   help="the two-drone, one-shot .scn file")
    p.add_argument("--keep", type=Path, default=None,
                   help="copy the first run's ACMI here (for the manual Tacview check)")
    args = p.parse_args()

    with tempfile.TemporaryDirectory() as tmp:
        first = Path(tmp) / "eng1.acmi"
        second = Path(tmp) / "eng2.acmi"
        error = run_runner(args.run, args.scenario, first)
        if error is not None:
            print(f"FAIL: {error}")
            return 1
        error = run_runner(args.run, args.scenario, second)
        if error is not None:
            print(f"FAIL: {error}")
            return 1
        if first.read_bytes() != second.read_bytes():
            print(f"FAIL: two runs of {args.scenario.name} produced different ACMI bytes "
                  "(DR-02: the dump must be deterministic)")
            return 1
        if args.keep is not None:
            shutil.copyfile(first, args.keep)

        objects, removed, markers, error = parse_acmi(first)
        if error is not None:
            print(f"FAIL: {error}")
            return 1

    if markers == 0:
        print(f"FAIL: {args.scenario.name}'s ACMI carries no samples")
        return 1
    if len(objects) != 3:
        print(f"FAIL: expected three objects (two drones + the round), found {len(objects)}: "
              f"{sorted(objects)}")
        return 1

    drones = sorted(oid for oid, o in objects.items() if o["props"].get("Name") == "Drone")
    muns = sorted(oid for oid, o in objects.items() if o["props"].get("Type") == "Weapon+Missile")
    if len(drones) != 2 or len(muns) != 1:
        names = sorted(o["props"].get("Name", "?") for o in objects.values())
        print(f"FAIL: expected two drones and one munition, got {names}")
        return 1
    mun = objects[muns[0]]
    props = mun["props"]

    # The munition's properties (P3b's content): speed, Mach and g on every
    # line; and — the round being unguided, with no MunitionSeeker at all — no
    # SeekerState and no TargetId. The absence is the honest answer, and it is
    # what the file must carry: lock/lock-lost cannot be shown for a round
    # with no seeker.
    for key in ("Speed", "Mach", "G"):
        if key not in props:
            print(f"FAIL: the munition's lines carry no {key} property")
            return 1
    for key in ("SeekerState", "TargetId"):
        if key in props:
            print(f"FAIL: the unguided round carries {key}; it has no seeker")
            return 1

    # The events, implicitly (ACMI has no discrete event lines): launch is the
    # object's first appearance — the round is not in the file's first sample
    # (it launches mid-engagement) while the drones are present from the
    # first; fuzed/destroyed is the removal — the round is gone by the end of
    # the file, the drones are not.
    first_sample = min(o["first_sample"] for o in objects.values())
    if mun["first_sample"] <= first_sample:
        print(f"FAIL: the munition is present from the first sample; it should launch "
              f"mid-engagement (its first appearance is its launch)")
        return 1
    for oid in drones:
        if objects[oid]["first_sample"] != first_sample:
            print(f"FAIL: drone {oid} does not appear in the first sample; the drones "
                  f"are present from the start")
            return 1
    if muns[0] not in removed:
        print(f"FAIL: the munition {muns[0]} is not removed by the end of the file; its "
              f"fuzed/destroyed event is the removal line")
        return 1
    for oid in drones:
        if oid in removed:
            print(f"FAIL: drone {oid} is removed; the drones survive the engagement")
            return 1

    print(f"PASS: {args.scenario.name}'s ACMI is written, non-empty, deterministic, and "
          f"carries three objects ({', '.join(drones + muns)}): two drones from the first "
          f"sample, the round launching mid-engagement with its Speed/Mach/G and no seeker "
          f"properties, removed by the end ({markers} samples, two runs byte-identical)")
    return 0


if __name__ == "__main__":
    sys.exit(main())