#!/usr/bin/env python3
"""Every number in data/fm/ must say where it came from (M3 acceptance).

Each CSV under data/fm/ needs:
  * a comment header (lines starting with '#') naming the source document
    with a URL, or the estimation method for estimated data;
  * 'value', 'page' and 'status' columns, and a non-empty page and status
    on every row;
  * a status from the known set: values read from a scan are A=B, B=B2,
    review, SI=US, B=text or figure (see tools/fm_tables/README.md), and
    values stated in a public document are 'published'; these need a page; values that are not from a published table are 'estimated' and
    need a non-empty 'basis' column naming the method and its anchors.

    check_fm_provenance.py data/fm
"""
from __future__ import annotations

import csv
import math
import sys
from pathlib import Path

READ = {"A=B", "B=B2", "review", "SI=US", "B=text", "figure", "published"}
ESTIMATED = "estimated"


def check(path: Path) -> list[str]:
    errs = []
    lines = path.read_text().splitlines()
    head = [ln for ln in lines if ln.startswith("#")]
    body = [ln for ln in lines if ln.strip() and not ln.startswith("#")]
    if not any("http" in ln for ln in head):
        errs.append("no source URL in the comment header")
    if not body:
        return errs + ["no data"]
    rows = list(csv.DictReader(body))
    cols = set(rows[0].keys()) if rows else set()
    for need in ("value", "status"):
        if need not in cols:
            errs.append(f"no '{need}' column")
    if errs:
        return errs
    for n, r in enumerate(rows, start=2 + len(head)):
        st = (r.get("status") or "").strip()
        try:
            if not math.isfinite(float(r["value"])):
                raise ValueError
        except ValueError:
            errs.append(f"line {n}: value {r['value']!r} is not a finite number")
        if st in READ:
            if not (r.get("page") or "").strip():
                errs.append(f"line {n}: no page")
        elif st == ESTIMATED:
            if not (r.get("basis") or "").strip():
                errs.append(f"line {n}: estimated value without a basis")
        else:
            errs.append(f"line {n}: unknown status {st!r}")
    return errs


def main() -> int:
    root = Path(sys.argv[1] if len(sys.argv) > 1 else "data/fm")
    files = sorted(root.rglob("*.csv"))
    bad = 0
    values = 0
    for f in files:
        errs = check(f)
        values += sum(1 for ln in f.read_text().splitlines() if ln.strip() and not ln.startswith("#")) - 1
        for e in errs[:5]:
            print(f"FAIL {f}: {e}")
        bad += bool(errs)
    if not files:
        print(f"FAIL: no CSV files under {root}")
        return 1
    print(f"{'FAIL' if bad else 'PASS'}: {len(files)} files, {values} values, {bad} files without full provenance")
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
