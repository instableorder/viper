#!/usr/bin/env python3
"""weapons_gate.py — the weapon change gate of a pull request (W18).

Fails when data/weapons/** or game/weapons/** changed and no file under
tests/weapons/**/golden/** did, unless the pull request body states why the
goldens stay unchanged, on a line

    Weapons-goldens-unchanged: <reason>

In CI it compares HEAD with the pull request's base commit from the GitHub
event, and does nothing on other events or when that commit cannot be fetched.
Locally: weapons_gate.py --base <rev> [--head <rev>] [--body-file <path>].
"""
from __future__ import annotations

import argparse
import json
import os
import subprocess
import sys
from pathlib import PurePosixPath

WATCHED_PREFIXES = ("data/weapons/", "game/weapons/")
GOLDEN_PREFIX = "tests/weapons/"


def is_golden(path: str) -> bool:
    return path.startswith(GOLDEN_PREFIX) and "golden" in PurePosixPath(path).parts[2:-1]


def git(*args: str, check: bool = True) -> subprocess.CompletedProcess[str]:
    return subprocess.run(["git", *args], check=check, capture_output=True, text=True)


def has_commit(rev: str) -> bool:
    return git("cat-file", "-e", f"{rev}^{{commit}}", check=False).returncode == 0


def event_base() -> str | None:
    """The pull request's base commit, fetched if the checkout lacks it."""
    if os.environ.get("GITHUB_EVENT_NAME") != "pull_request":
        print("weapons_gate: not a pull request, skipped")
        return None
    with open(os.environ["GITHUB_EVENT_PATH"], encoding="utf-8") as fh:
        event = json.load(fh)
    base = event["pull_request"]["base"]["sha"]
    if event["pull_request"].get("body"):
        with open("/tmp/weapons_gate_pr_body.txt", "w", encoding="utf-8") as fh:
            fh.write(event["pull_request"]["body"])
        os.environ["WEAPONS_GATE_BODY_FILE"] = "/tmp/weapons_gate_pr_body.txt"
    if not has_commit(base):
        git("fetch", "--no-tags", "--depth=1", "origin", base, check=False)
    return base


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Fail a change to weapon data or code that re-records no weapon golden.")
    parser.add_argument("--base", help="base revision (default: the pull request's base commit)")
    parser.add_argument("--head", default="HEAD", help="changed revision (default: HEAD)")
    parser.add_argument("--body-file",
                        default=os.environ.get("WEAPONS_GATE_BODY_FILE"),
                        help="pull request body file, for the Weapons-goldens-unchanged exception")
    args = parser.parse_args()
    if args.body_file is None:
        # event_base() writes the pull request body to a file and sets this.
        args.body_file = os.environ.get("WEAPONS_GATE_BODY_FILE")

    base = args.base or event_base()
    if args.body_file is None:
        args.body_file = os.environ.get("WEAPONS_GATE_BODY_FILE")
    if base is None:
        return 0
    if not has_commit(base):
        print(f"::warning::weapons_gate: base {base} is not available, skipped")
        return 0

    diff = git("diff", "--name-only", "--no-renames", "-z", base, args.head)
    changed = [path for path in diff.stdout.split("\0") if path]
    watched = [path for path in changed if path.startswith(WATCHED_PREFIXES)]
    if not watched:
        print("weapons_gate: no weapon data or code changed")
        return 0
    if any(is_golden(path) for path in changed):
        print("weapons_gate: weapon change comes with re-recorded goldens")
        return 0
    if args.body_file and os.path.exists(args.body_file):
        with open(args.body_file, encoding="utf-8") as fh:
            for line in fh:
                if line.startswith("Weapons-goldens-unchanged:") and line.split(":", 1)[1].strip():
                    print(f"weapons_gate: exception accepted: {line.strip()}")
                    return 0

    print("::error::weapons_gate: a change under data/weapons/ or game/weapons/ must re-record "
          "the goldens under tests/weapons/ with a reason, or leave them unchanged; this gate "
          "fails such a change when no golden changed.", file=sys.stderr)
    for path in watched:
        print(f"  {path}", file=sys.stderr)
    return 1


if __name__ == "__main__":
    sys.exit(main())
