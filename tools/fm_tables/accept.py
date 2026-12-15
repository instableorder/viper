#!/usr/bin/env python3
"""Record review decisions for the open cells of a page after looking at them.

    accept.py PAGE B [r,c ...]          take pass B's reading for these cells
    accept.py PAGE A [r,c ...]          take pass A's reading
    accept.py PAGE r,c=VALUE ...        a reading of my own

Without cells, B or A applies to every open cell. Each line in
review/pNNN.txt keeps the two readings in its note so the decision stays
auditable.
"""
import sys
from pathlib import Path

import transcribe as T

page = int(sys.argv[1])
args = sys.argv[2:]
opened = T.open_cells(page)
done = T.read_review(page)
path = T.HERE / "review" / f"p{page:03d}.txt"
lines = [] if path.exists() else [
    f"# TP-1538 Table III, PDF page {page}. Decisions from the zoomed cell images "
    "(transcribe.py crops).\n"]
mode = None
picked = []
for a in args:
    if a in ("A", "B"):
        mode = a
    elif "=" in a:
        rc, v = a.split("=")
        r, c = map(int, rc.split(","))
        picked.append(((r, c), v, "own reading"))
    else:
        r, c = map(int, a.split(","))
        picked.append(((r, c), None, mode))
if mode and not any(p[2] == mode for p in picked):
    picked += [(k, None, mode) for k in opened if k not in done]
for (r, c), v, how in picked:
    va, vb, _ = opened.get((r, c), ("", "", ""))
    if v is None:
        v = va if how == "A" else vb
    lines.append(f"{r} {c} {v}   # image reads {v} (pass A {va}, pass B {vb})\n")
with path.open("a") as f:
    f.writelines(lines)
print(f"p{page}: {len(picked)} decisions recorded")
