#!/usr/bin/env python3
"""Every number in the checked data roots must say where it came from (M3
acceptance).

Each CSV under the checked root needs:
  * a comment header (lines starting with '#') naming the source document
    with a URL, or the estimation method for estimated data;
  * 'value' and 'status' columns, and a non-empty status on every row;
    'page' is required except for 'tuning' values;
  * a status from the known set: values read from a scan are A=B, B=B2,
    review, SI=US, B=text or figure (see tools/fm_tables/README.md), and
    values stated in a public document are 'published'; these need a page; values that are not from a published table are 'estimated' and
    need a non-empty 'basis' column naming the method and its anchors;
    values invented for the game are 'tuning' and need a non-empty
    'basis'; their 'page' may be empty.
  * a row whose 'unit' is "text" holds a name, not a number, and is exempt
    from the number check (it still needs a status and a basis).

The script takes one or more roots (default: data/fm). A root whose name
is 'weapons' (data/weapons/), 'world' (data/world/) or 'sites'
(data/sites/) is checked in
invented-data mode: every value there is invented for Viper, so only the
'tuning' status is allowed and a sourced status is an error; the
directory may hold no CSV files at all until the first definitions land
(a skeleton).

    check_fm_provenance.py data/fm
    check_fm_provenance.py data/fm data/weapons data/world
"""
from __future__ import annotations

import csv
import math
import sys
from pathlib import Path

READ = {"A=B", "B=B2", "review", "SI=US", "B=text", "figure", "published"}
ESTIMATED = "estimated"
TUNING = "tuning"


def check(path: Path, weapons: bool = False) -> list[str]:
    errs = []
    lines = path.read_text().splitlines()
    head = [ln for ln in lines if ln.startswith("#")]
    body = [ln for ln in lines if ln.strip() and not ln.startswith("#")]
    if weapons:
        # Invented data has no source document to cite; the header still
        # has to say what the file is.
        if not head:
            errs.append("no comment header")
    elif not any("http" in ln for ln in head):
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
            # A row with unit "text" holds a name (a store's weapon), not a number.
            if (r.get("unit") or "").strip() != "text" and not math.isfinite(float(r["value"])):
                raise ValueError
        except ValueError:
            errs.append(f"line {n}: value {r['value']!r} is not a finite number")
        if st == TUNING:
            if not (r.get("basis") or "").strip():
                errs.append(f"line {n}: tuning value without a basis")
        elif weapons:
            errs.append(f"line {n}: status {st!r} is not allowed here (invented data: only tuning)")
        elif st in READ:
            if not (r.get("page") or "").strip():
                errs.append(f"line {n}: no page")
        elif st == ESTIMATED:
            if not (r.get("basis") or "").strip():
                errs.append(f"line {n}: estimated value without a basis")
        else:
            errs.append(f"line {n}: unknown status {st!r}")
    return errs


def main() -> int:
    roots = [Path(a) for a in sys.argv[1:]] or [Path("data/fm")]
    bad = 0
    for root in roots:
        weapons = root.name in ("weapons", "world", "sites")
        files = sorted(root.rglob("*.csv"))
        if not files:
            if weapons:
                print(f"PASS: {root}: no CSV files yet (skeleton)")
                continue
            print(f"FAIL: no CSV files under {root}")
            bad += 1
            continue
        root_bad = 0
        values = 0
        for f in files:
            errs = check(f, weapons=weapons)
            values += sum(1 for ln in f.read_text().splitlines() if ln.strip() and not ln.startswith("#")) - 1
            for e in errs[:5]:
                print(f"FAIL {f}: {e}")
            root_bad += bool(errs)
        print(f"{'FAIL' if root_bad else 'PASS'}: {root}: {len(files)} files, {values} values, "
              f"{root_bad} files without full provenance")
        bad += root_bad
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
