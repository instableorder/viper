#!/usr/bin/env python3
"""Source rules from DR-02 that the compiler cannot enforce.

* No wall-clock reads outside engine/platform (sim code must not see time).
* No containers with library-dependent iteration order in engine code.
* No unseeded or global random sources anywhere in engine code.
* No fast-math or FP-contraction pragmas anywhere.
"""
from __future__ import annotations

import re
import sys
from pathlib import Path

SOURCE_SUFFIXES = {".h", ".hpp", ".c", ".cc", ".cpp", ".cxx", ".inl", ".ipp"}

RULES: list[tuple[str, re.Pattern[str], str]] = [
    ("engine/", re.compile(r"#\s*include\s*<(chrono|ctime|time\.h|sys/time\.h)>"),
     "wall-clock header outside engine/platform"),
    ("engine/", re.compile(r"\b(system_clock|steady_clock|high_resolution_clock|QueryPerformanceCounter|clock_gettime)\b"),
     "wall-clock read outside engine/platform"),
    ("engine/", re.compile(r"\bstd::unordered_(map|set|multimap|multiset)\b"),
     "unordered container (library-dependent iteration order) in engine code"),
    ("engine/", re.compile(r"\b(std::random_device|std::rand|srand)\b|[^:\w]rand\s*\("),
     "unseeded/global random source in engine code"),
    ("", re.compile(r"#\s*pragma\s+(STDC\s+FP_CONTRACT\s+ON|clang\s+fp\s+contract\s*\(\s*fast|float_control|fp_contract\s*\(\s*on)"),
     "pragma that enables FP contraction or relaxes FP semantics"),
    ("", re.compile(r"#\s*pragma\s+GCC\s+optimize.*fast-math"),
     "fast-math pragma"),
]

EXEMPT_DIRS = ("engine/platform/",)
SCANNED_ROOTS = ("engine", "game", "tests", "tools")


def main() -> int:
    root = Path(sys.argv[1] if len(sys.argv) > 1 else ".").resolve()
    problems: list[str] = []
    scanned = 0
    for top in SCANNED_ROOTS:
        for f in sorted((root / top).rglob("*")):
            if f.suffix not in SOURCE_SUFFIXES or not f.is_file():
                continue
            rel = f.relative_to(root).as_posix()
            scanned += 1
            for no, line in enumerate(f.read_text(encoding="utf-8").splitlines(), start=1):
                code = line.split("//", 1)[0]
                for prefix, pattern, why in RULES:
                    if not rel.startswith(prefix) or rel.startswith(EXEMPT_DIRS):
                        continue
                    if pattern.search(code):
                        problems.append(f"{rel}:{no}: {why}: {line.strip()}")
    if problems:
        print("FAIL: sim source rules (DR-02)")
        for msg in problems:
            print(f"  {msg}")
        return 1
    print(f"PASS: {scanned} source files follow the DR-02 source rules")
    return 0


if __name__ == "__main__":
    sys.exit(main())
