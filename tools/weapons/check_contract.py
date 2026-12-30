#!/usr/bin/env python3
"""Consistency of the weapons feel contract with the scenarios (W18 P1).

Every `- ` line of tests/weapons/feel/contract.md is a statement:

    - [firm|skill] <statement> — <file>.scn[, <file>.scn]

Fails if a statement is malformed or names no scenario, if it names a scenario
that does not exist, or if a scenario is named by no statement.
"""
from __future__ import annotations

import argparse
import re
import sys
from pathlib import Path
from typing import NamedTuple

WEAPONS_TESTS = Path(__file__).resolve().parents[2] / "tests" / "weapons"
STATEMENT = re.compile(r"- \[(?P<kind>firm|skill)\] (?P<text>.+)")


class Statement(NamedTuple):
    line: int
    weapon: str
    kind: str
    text: str
    scenarios: list[str]


def parse(contract: Path) -> tuple[list[Statement], list[str]]:
    statements = []
    errors = []
    weapon = ""
    for number, line in enumerate(contract.read_text(encoding="utf-8").splitlines(), 1):
        if line.startswith("## "):
            weapon = line[3:].strip()
        if not line.startswith("- "):
            continue
        where = f"{contract.name}:{number}"
        match = STATEMENT.fullmatch(line.rstrip())
        if match is None:
            errors.append(f"{where}: not a '- [firm|skill] ...' statement: {line}")
            continue
        text, separator, files = match["text"].rpartition(" — ")
        if not separator:
            errors.append(f"{where}: statement has no scenario: {match['text']}")
            continue
        names = [part.strip() for part in files.split(",")]
        statements.append(Statement(number, weapon, match["kind"], text, names))
    return statements, errors


def check(contract: Path, scenarios: Path) -> list[str]:
    existing = {path.name for path in scenarios.glob("*.scn")}
    mapped: set[str] = set()
    statements, errors = parse(contract)
    for statement in statements:
        for name in statement.scenarios:
            if name in existing:
                mapped.add(name)
            else:
                errors.append(
                    f"{contract.name}:{statement.line}: missing scenario '{name}' "
                    f"for statement: {statement.text}"
                )
    errors.extend(f"unmapped scenario: {name}" for name in sorted(existing - mapped))
    return errors


def main() -> int:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--contract", type=Path, default=WEAPONS_TESTS / "feel" / "contract.md")
    p.add_argument("--scenarios", type=Path, default=WEAPONS_TESTS / "scenarios")
    args = p.parse_args()

    errors = check(args.contract, args.scenarios)
    for error in errors:
        print(f"FAIL: {error}")
    if errors:
        return 1
    print("PASS: every statement has a scenario and every scenario a statement")
    return 0


if __name__ == "__main__":
    sys.exit(main())
