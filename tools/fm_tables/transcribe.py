#!/usr/bin/env python3
"""Transcribe TP-1538 Table III from the scanned PDF, with two passes.

Pass A is machine reading: cell segmentation (scan.py) plus a nearest-
neighbour digit classifier trained on glyphs cut from the same scans
(glyphs.py). Pass B is an independent reading of the page images by a model
or person, typed into passes/B/pNNN.txt in the printed row layout.
reconcile compares the two; every disagreement or low-confidence cell must
have a resolution in review/pNNN.txt, decided from the zoomed cell image,
before the table is written to data/fm/tp1538/.

    transcribe.py passA  --pdf TP1538.pdf PAGE...
    transcribe.py crops  --pdf TP1538.pdf PAGE      (images of open cells)
    transcribe.py reconcile --pdf TP1538.pdf PAGE...
"""
from __future__ import annotations

import argparse
import csv
import json
import sys
from pathlib import Path

import cv2
import numpy as np

import glyphs
import scan

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent.parent
CFG = json.loads((HERE / "tp1538_pages.json").read_text())
CACHE = ROOT / "build" / "fm_tables"
OUT = ROOT / "data" / "fm" / "tp1538"
LOW_MARGIN = 0.06   # classifier margin below which a digit is reviewed


def page_grid(pdf: Path, page: int):
    e = CFG["pages"][str(page)]
    img, ink = scan.load(scan.render(pdf, page, CACHE / "pages"), e["rotation"])
    g = scan.grid(scan.find_boxes(ink, min_w=140))
    return e, img, ink, g


def alpha_list(kind: str) -> list[float]:
    return CFG["breakpoints"]["alpha_" + kind]


def slots(e: dict) -> list[tuple[int, int, float, float]]:
    """(printed row, printed col, alpha, beta) for an alpha-beta page."""
    bp = CFG["breakpoints"]
    alphas = alpha_list(e["tables"][0]["alpha"])
    out = []
    for i, a in enumerate(alphas):
        for c, b in enumerate(bp["beta_row1"]):
            out.append((2 * i, c, a, b))
        for c, b in enumerate(bp["beta_row2"]):
            out.append((2 * i + 1, c, a, b))
    return out


def read_cell(ink, box, clf) -> tuple[str, float, str]:
    """(printed text, min digit margin, problems)

    Digits are placed in character slots counted from the right at the
    printer's fixed pitch: slots 0-4 are the five decimals, slot 5 is the
    decimal point, slots 6+ the integer part. A piece found in slot 5 is the
    point fused to a digit by ink spread and is dropped.
    """
    cell = scan.cut(ink, box)
    probs = []
    if not cell.digits:
        return "?", 0.0, "empty"
    x_last = max(x for x, _ in cell.digits)
    by_slot: dict[int, tuple[str, float]] = {}
    for x, g in cell.digits:
        k = int(round((x_last - x) / scan.PITCH))
        if k == 5:
            continue
        d, _, m = clf.classify(glyphs.normalise(g))
        if k in by_slot:
            probs.append(f"slot{k}-twice")
            m = 0.0
        by_slot[k] = (d, m)
    if cell.dot_x is not None and int(round((x_last - cell.dot_x) / scan.PITCH)) != 5:
        probs.append("dot-misplaced")
    dec = [by_slot.get(k, ("?", 0.0)) for k in range(4, -1, -1)]
    ints = [by_slot[k] for k in sorted((k for k in by_slot if k > 5), reverse=True)]
    if any(d == "?" for d, _ in dec):
        probs.append("missing-decimal")
    margins = [m for _, m in dec + ints]
    text = ("-" if cell.minus else "") + "".join(d for d, _ in ints) + "." + "".join(d for d, _ in dec)
    return text, min(margins), ",".join(probs)


def fallback_box(ink, g, r, c):
    """A number the grid missed (narrow digits such as -.01130 fall under the
    width filter): look for any glyph cluster at the expected slot."""
    if r >= len(g.rows) or c >= len(g.cols):
        return None
    near = [b for b in scan.find_boxes(ink, min_w=10)
            if abs(b.cx - g.cols[c]) < 110 and abs(b.cy - g.rows[r]) < 14]
    if not near:
        return None
    x0 = min(b.x for b in near)
    y0 = min(b.y for b in near)
    x1 = max(b.x + b.w for b in near)
    y1 = max(b.y + b.h for b in near)
    return scan.Box(x0, y0, x1 - x0, y1 - y0)


def pass_a(pdf: Path, page: int) -> None:
    e, img, ink, g = page_grid(pdf, page)
    clf = glyphs.Classifier()
    nrows = 2 * len(alpha_list(e["tables"][0]["alpha"]))
    lines, flags = [], {}
    for r in range(nrows):
        vals = []
        for c in range(9 if r % 2 == 0 else 10):
            box = g.cells.get((r, c)) or fallback_box(ink, g, r, c)
            if box is None:
                vals.append("?")
                flags[f"{r},{c}"] = {"problem": "no-cell"}
                continue
            text, margin, probs = read_cell(ink, box, clf)
            vals.append(text)
            if probs or margin < LOW_MARGIN:
                flags[f"{r},{c}"] = {"margin": round(margin, 3), "problem": probs}
        lines.append(" ".join(vals))
    if len(g.rows) != nrows:
        print(f"p{page}: WARNING {len(g.rows)} rows found, expected {nrows}")
    d = HERE / "passes" / "A"
    d.mkdir(parents=True, exist_ok=True)
    (d / f"p{page:03d}.txt").write_text("\n".join(lines) + "\n")
    (d / f"p{page:03d}.flags.json").write_text(json.dumps(flags, indent=1) + "\n")
    print(f"p{page}: pass A written, {len(flags)} flagged cells")


def read_pass(kind: str, page: int) -> list[list[str]]:
    p = HERE / "passes" / kind / f"p{page:03d}.txt"
    return [ln.split() for ln in p.read_text().splitlines() if ln.strip()]


def read_review(page: int) -> dict[tuple[int, int], tuple[str, str]]:
    """review/pNNN.txt lines: 'row col value  # note'"""
    p = HERE / "review" / f"p{page:03d}.txt"
    out = {}
    if p.exists():
        for ln in p.read_text().splitlines():
            body, _, note = ln.partition("#")
            if not body.strip():
                continue
            r, c, v = body.split()
            out[(int(r), int(c))] = (v, note.strip())
    return out


def value(text: str) -> float:
    t = text.replace("+", "")
    if t.startswith("-."):
        t = "-0" + t[1:]
    elif t.startswith("."):
        t = "0" + t
    return float(t)


def open_cells(page: int) -> dict[tuple[int, int], tuple[str, str, str]]:
    """Cells that need a review decision: the two passes disagree, or one
    could not read the cell. A low-confidence pass-A digit that agrees with
    pass B is accepted (two independent readings agree)."""
    a, b = read_pass("A", page), read_pass("B", page)
    flags = json.loads((HERE / "passes" / "A" / f"p{page:03d}.flags.json").read_text())
    out = {}
    for r, (ra, rb) in enumerate(zip(a, b, strict=True)):
        for c, (va, vb) in enumerate(zip(ra, rb, strict=True)):
            if "?" in va or "?" in vb or value(va) != value(vb):
                out[(r, c)] = (va, vb, json.dumps(flags.get(f"{r},{c}", {})))
    return out


def crops(pdf: Path, page: int) -> None:
    e, img, ink, g = page_grid(pdf, page)
    rev = read_review(page)
    todo = {k: v for k, v in open_cells(page).items() if k not in rev}
    d = CACHE / "crops"
    d.mkdir(parents=True, exist_ok=True)
    for old in d.glob(f"p{page:03d}_*.png"):
        old.unlink()
    tiles = []
    for (r, c), (va, vb, why) in sorted(todo.items()):
        box = g.cells.get((r, c))
        if box is None:
            y = int(g.rows[r]) if r < len(g.rows) else 0
            x = int(g.cols[c]) if c < len(g.cols) else 0
            box = scan.Box(x - 100, y - 20, 200, 40)
        t = img[max(box.y - 30, 0):box.y + box.h + 30, max(box.x - 60, 0):box.x + box.w + 60]
        t = cv2.resize(t, None, fx=2, fy=2, interpolation=cv2.INTER_CUBIC)
        lab = np.full((40, t.shape[1]), 255, np.uint8)
        cv2.putText(lab, f"r{r} c{c}  A={va}  B={vb}", (5, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.8, 0, 2)
        tiles.append(np.vstack([lab, t]))
        print(f"r{r} c{c}: A={va} B={vb}  {why}")
    if tiles:
        w = max(t.shape[1] for t in tiles)
        tiles = [cv2.copyMakeBorder(t, 0, 10, 0, w - t.shape[1], cv2.BORDER_CONSTANT, value=255) for t in tiles]
        per = 12
        for k in range(0, len(tiles), per):
            part = tiles[k:k + per]
            half = (len(part) + 1) // 2
            left = np.vstack(part[:half])
            right = np.vstack(part[half:]) if part[half:] else np.full((left.shape[0], w), 255, np.uint8)
            hh = max(left.shape[0], right.shape[0])
            left, right = (cv2.copyMakeBorder(x, 0, hh - x.shape[0], 0, 0, cv2.BORDER_CONSTANT,
                                              value=255) for x in (left, right))
            cv2.imwrite(str(d / f"p{page:03d}_{k // per}.png"), np.hstack([left, right]))
        print(f"{len(tiles)} open cells; images in {d}")


def reconcile(pdf: Path, page: int) -> bool:
    e = CFG["pages"][str(page)]
    a, b = read_pass("A", page), read_pass("B", page)
    rev = read_review(page)
    opened = open_cells(page)
    missing = [k for k in opened if k not in rev]
    if missing:
        print(f"p{page}: {len(missing)} cells unresolved: {missing[:10]}")
        return False
    tab = e["tables"][0]
    rows = []
    for r, c, al, be in slots(e):
        if (r, c) in rev:
            txt, note = rev[(r, c)]
            status = "review"
        else:
            txt, status = b[r][c], "A=B"
        rows.append((al, be, value(txt), txt, status))
    OUT.mkdir(parents=True, exist_ok=True)
    src = CFG["source"]
    path = OUT / f"{tab['id']}.csv"
    with path.open("w", newline="") as f:
        f.write(f"# {tab['id']}: {src['report']}, {src['table']}\n")
        f.write(f"# printed page {e['printed_page']} (PDF page {page} of the NTRS scan), {src['url']}\n")
        f.write("# Transcribed by tools/fm_tables (pass A machine, pass B visual, review); "
                "status per value: A=B both passes agree, review = decided from the page image "
                f"(tools/fm_tables/review/p{page:03d}.txt)\n")
        w = csv.writer(f, lineterminator="\n")
        w.writerow(["alpha_deg", "beta_deg", "value", "printed", "page", "status"])
        for al, be, v, txt, st in rows:
            w.writerow([al, be, repr(v), txt, e["printed_page"], st])
    print(f"p{page}: wrote {path.relative_to(ROOT)} ({len(rows)} values, {len(rev)} reviewed)")
    return True


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("cmd", choices=["passA", "crops", "reconcile"])
    ap.add_argument("--pdf", type=Path, required=True)
    ap.add_argument("pages", nargs="+", type=int)
    args = ap.parse_args()
    ok = True
    for p in args.pages:
        if args.cmd == "passA":
            pass_a(args.pdf, p)
        elif args.cmd == "crops":
            crops(args.pdf, p)
        else:
            ok &= reconcile(args.pdf, p)
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
