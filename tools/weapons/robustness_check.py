#!/usr/bin/env python3
"""Robustness of the weapons feel contract under perturbation (W18 P2).

For every scenario of every statement in tests/weapons/feel/contract.md: the
unperturbed run, then the runner's perturbed copies (--perturb). A [firm]
statement needs every run to pass, over the 16 copies of all axes; a [skill]
statement needs the unperturbed runs to pass and at least one timing-only copy
to fail, so that the outcome depends on how the fight is flown.
"""
from __future__ import annotations

import argparse
import csv
import os
import subprocess
import sys
import tempfile
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from typing import NamedTuple

from check_contract import WEAPONS_TESTS, Statement, parse


class Sweep(NamedTuple):
    nominal: bool
    failed: list[int]
    copies: int


class RunnerError(Exception):
    pass


def run(command: list[str]) -> bool:
    proc = subprocess.run(command, capture_output=True, text=True)
    if proc.returncode not in (0, 1):
        raise RunnerError(f"{' '.join(command)}: exit {proc.returncode}\n{proc.stdout}{proc.stderr}")
    return proc.returncode == 0


AXIS = {"firm": "all", "skill": "timing"}


def sweep(runner: str, scenario: Path, axis: str, out: Path) -> Sweep:
    nominal = run([runner, str(scenario)])
    run([runner, "--perturb", str(scenario), "--axis", axis, "--perturb-out", str(out)])
    with out.open(newline="") as handle:
        verdicts = {int(row["copy"]): row["verdict"] for row in csv.DictReader(handle)}
    return Sweep(nominal, [copy for copy, verdict in verdicts.items() if verdict != "pass"], len(verdicts))


def holds(statement: Statement, sweeps: list[Sweep]) -> bool:
    if not all(s.nominal for s in sweeps):
        return False
    every_copy_passes = not any(s.failed for s in sweeps)
    return every_copy_passes if statement.kind == "firm" else not every_copy_passes


def sweeps_of(statement: Statement, results: dict[tuple[str, str], Sweep]) -> list[Sweep]:
    return [results[name, AXIS[statement.kind]] for name in statement.scenarios]


def table(statements: list[Statement], results: dict[tuple[str, str], Sweep]) -> list[str]:
    lines = [
        "| weapon | kind | statement | scenario | nominal | robustness | statement holds |",
        "|---|---|---|---|---|---|---|",
    ]
    for statement in statements:
        sweeps = sweeps_of(statement, results)
        verdict = "yes" if holds(statement, sweeps) else "NO"
        for name, s in zip(statement.scenarios, sweeps):
            lines.append(
                f"| {statement.weapon} | {statement.kind} | {statement.text} | {name} "
                f"| {'pass' if s.nominal else 'FAIL'} | {s.copies - len(s.failed)}/{s.copies} {AXIS[statement.kind]} | {verdict} |"
            )
    return lines


def backlog(statements: list[Statement], results: dict[tuple[str, str], Sweep]) -> list[str]:
    lines = [
        "## Tuning backlog: failing firm statements",
        "",
        "| weapon | statement | scenario | nominal | failing copies |",
        "|---|---|---|---|---|",
    ]
    for statement in statements:
        if statement.kind != "firm":
            continue
        for name, s in zip(statement.scenarios, sweeps_of(statement, results)):
            if s.failed or not s.nominal:
                lines.append(
                    f"| {statement.weapon} | {statement.text} | {name} "
                    f"| {'pass' if s.nominal else 'FAIL'} | {', '.join(map(str, s.failed))} |"
                )
    return lines


def main() -> int:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--run", required=True, help="viper_wpn_scenario executable")
    p.add_argument("--contract", type=Path, default=WEAPONS_TESTS / "feel" / "contract.md")
    p.add_argument("--scenarios", type=Path, default=WEAPONS_TESTS / "scenarios")
    p.add_argument("--report", type=Path, help="also write the table to this Markdown file")
    p.add_argument("--jobs", type=int, default=os.cpu_count())
    args = p.parse_args()

    statements, errors = parse(args.contract)
    if errors or not statements:
        for error in errors or ["the contract has no statements"]:
            print(f"FAIL: {error}")
        return 1

    runs = sorted({(name, AXIS[s.kind]) for s in statements for name in s.scenarios})
    with tempfile.TemporaryDirectory() as tmp, ThreadPoolExecutor(args.jobs) as pool:
        futures = {
            (name, axis): pool.submit(sweep, args.run, args.scenarios / name, axis, Path(tmp) / f"{name}.{axis}.csv")
            for name, axis in runs
        }
        try:
            results = {key: future.result() for key, future in futures.items()}
        except RunnerError as error:
            print(f"FAIL: {error}")
            return 1

    lines = table(statements, results) + ["", *backlog(statements, results)]
    print("\n".join(lines))
    if args.report:
        args.report.parent.mkdir(parents=True, exist_ok=True)
        args.report.write_text("# Weapons robustness\n\n" + "\n".join(lines) + "\n", encoding="utf-8")

    failed = [s for s in statements if not holds(s, sweeps_of(s, results))]
    for statement in failed:
        print(f"FAIL: {args.contract.name}:{statement.line}: {statement.weapon} [{statement.kind}] {statement.text}")
    print(f"{len(statements) - len(failed)}/{len(statements)} statements hold")
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
