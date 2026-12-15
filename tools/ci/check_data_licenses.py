#!/usr/bin/env python3
"""Fail if any file under data/ is not listed in data/LICENSES.md.

Every data file needs a row in the table in data/LICENSES.md whose first
column is its path relative to data/ (in backticks), with a source URL and a
licence. A directory entry ending in '/' covers every file below it, for
large generated sets that share one source.
"""
from __future__ import annotations

import re
import sys
from pathlib import Path

EXEMPT = {"LICENSES.md", "README.md"}
ROW = re.compile(r"^\|\s*`([^`]+)`\s*\|\s*([^|]*)\|\s*([^|]*)\|")


def main() -> int:
    data = Path(sys.argv[1] if len(sys.argv) > 1 else "data")
    manifest = data / "LICENSES.md"
    if not manifest.exists():
        print(f"FAIL: {manifest} is missing")
        return 1

    entries: dict[str, tuple[str, str]] = {}
    problems: list[str] = []
    for line in manifest.read_text(encoding="utf-8").splitlines():
        m = ROW.match(line)
        if not m:
            continue
        path, source, licence = (g.strip() for g in m.groups())
        if not source.startswith("http"):
            problems.append(f"{path}: source must be a URL, got '{source}'")
        if not licence:
            problems.append(f"{path}: licence is empty")
        entries[path] = (source, licence)

    for f in sorted(p for p in data.rglob("*") if p.is_file()):
        rel = f.relative_to(data).as_posix()
        if rel in EXEMPT:
            continue
        covered = rel in entries or any(k.endswith("/") and rel.startswith(k) for k in entries)
        if not covered:
            problems.append(f"{rel}: not listed in LICENSES.md")

    if problems:
        print("FAIL: data licence check")
        for msg in problems:
            print(f"  {msg}")
        return 1
    print(f"PASS: {len(entries)} licence entries, every data file covered")
    return 0


if __name__ == "__main__":
    sys.exit(main())
