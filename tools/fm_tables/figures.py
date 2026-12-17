#!/usr/bin/env python3
"""Read plotted data points off scanned wind tunnel figures (NASA reports).

    figures.py --pdf-dir DIR [--only ID] [--write] [--check]

`figures.json` lists every figure panel that is read: the PDF, its page, the
pixel positions of labelled grid lines (the axis calibration), the plot area
and how the markers are found. The tool extracts the 1-bit page image with
`pdfimages` (poppler), fits pixel -> value per axis from the grid lines,
finds the markers and writes one CSV per panel under data/fm/.

Marker methods:
  * "blobs": microfiche plots with overprinted symbols (CR-3053 volume 2). A
    marker is a connected region where the local ink density is high; thin
    grid lines and the curve do not reach the threshold.
  * "holes": clean plots with hollow symbols (TP-3355). A marker is an
    enclosed background region of the symbol's size. Where two
    configurations share a plot, a rough "guide" curve in the entry selects
    the markers of the wanted one (it does not change any value).
  * "circles": circle symbols that sit on grid lines, so their inside is cut
    in pieces (TP-3355 figure 31): circle outlines by Hough transform, centre
    to about one pixel.

Every value gets status "figure" and the PDF page. A reading is as good as
the marker centre: about 0.1 deg, 0.01 in CL, 0.003 in Cm and 0.002 in CD on
the small-scale plots (see the README files next to the data).

--check re-reads the figures and fails if a CSV in the repository differs.
"""
from __future__ import annotations

import argparse
import json
import subprocess
import sys
import tempfile
from pathlib import Path

import cv2
import numpy as np

HERE = Path(__file__).resolve().parent
REPO = HERE.parent.parent


def page_image(pdf: Path, page: int, index: int) -> np.ndarray:
    """Ink mask (1 = ink) of image `index` on a PDF page."""
    with tempfile.TemporaryDirectory() as tmp:
        root = Path(tmp) / "p"
        subprocess.run(
            ["pdfimages", "-png", "-f", str(page), "-l", str(page), str(pdf), str(root)],
            check=True,
        )
        files = sorted(Path(tmp).glob("p-*.png"))
        img = cv2.imread(str(files[index]), cv2.IMREAD_GRAYSCALE)
    return (img < 128).astype(np.uint8)


def axis_fit(axis: dict) -> tuple[np.ndarray, float]:
    """Linear pixel -> value fit through the labelled grid lines.

    A scan is never exactly square to the page. Where it matters, the axis
    gives "skew" = [slope, at]: its grid lines were measured at position
    `at` along the other axis and move by `slope` pixels per pixel from
    there. read_panel removes that before using the fit."""
    px = np.array(axis["px"], dtype=float)
    val = np.array(axis["val"], dtype=float)
    fit = np.polyfit(px, val, 1)
    return fit, float(np.abs(np.polyval(fit, px) - val).max())


def find_blobs(ink: np.ndarray, spec: dict) -> list[tuple[float, float]]:
    box = spec.get("box", 21)
    density = cv2.boxFilter(ink.astype(np.float32), -1, (box, box))
    mask = (density > spec.get("density", 0.55)).astype(np.uint8)
    n, _, stats, centres = cv2.connectedComponentsWithStats(mask)
    lo, hi = spec.get("area", [250, 1500])
    return [
        (float(centres[k][0]), float(centres[k][1]))
        for k in range(1, n)
        if lo <= stats[k, cv2.CC_STAT_AREA] <= hi
    ]


def find_holes(ink: np.ndarray, spec: dict) -> list[tuple[float, float]]:
    n, _, stats, centres = cv2.connectedComponentsWithStats(1 - ink, connectivity=4)
    lo, hi = spec.get("size", [14, 34])
    flo, fhi = spec.get("fill", [0.5, 1.01])
    out = []
    for k in range(1, n):
        _, _, w, h, area = stats[k]
        if lo <= w <= hi and lo <= h <= hi and abs(int(w) - int(h)) <= 4:
            if flo <= area / (w * h) <= fhi:
                out.append((float(centres[k][0]), float(centres[k][1])))
    return out


def find_circles(gray: np.ndarray, spec: dict) -> list[tuple[float, float]]:
    blurred = cv2.GaussianBlur(gray, (5, 5), 1.2)
    lo, hi = spec.get("radius", [8, 15])
    found = cv2.HoughCircles(blurred, cv2.HOUGH_GRADIENT, dp=1, minDist=14, param1=120,
                             param2=spec.get("votes", 22), minRadius=lo, maxRadius=hi)
    return [] if found is None else [(float(x), float(y)) for x, y, _ in found[0]]


def read_panel(ink: np.ndarray, panel: dict) -> tuple[list[tuple[float, float]], float, float]:
    fx, rx = axis_fit(panel["x"])
    fy, ry = axis_fit(panel["y"])
    spec = panel["markers"]
    if spec["method"] == "holes":
        found = find_holes(ink, spec)
    elif spec["method"] == "circles":
        found = find_circles((1 - ink) * 255, spec)
    else:
        found = find_blobs(ink, spec)
    x0, x1, y0, y1 = panel["area"]
    skip = panel.get("skip", [])
    points = []
    for px, py in found:
        if not (x0 <= px <= x1 and y0 <= py <= y1):
            continue
        if any(a <= px <= b and c <= py <= d for a, b, c, d in skip):
            continue
        sx, ax = panel["x"].get("skew", [0.0, 0.0])
        sy, ay = panel["y"].get("skew", [0.0, 0.0])
        points.append((float(np.polyval(fx, px - sx * (py - ax))),
                       float(np.polyval(fy, py - sy * (px - ay)))))
    # The csv's first column is the independent variable of the table, which
    # is not always the plot's horizontal axis.
    if panel.get("swap"):
        points = [(b, a) for a, b in points]
    lim = panel.get("x_range")
    if lim:
        points = [p for p in points if lim[0] <= p[0] <= lim[1]]
    # Two configurations share a plot: keep the markers of the wanted curve,
    # the ones within "tol" of a rough guide through it. The guide only
    # selects markers; the values are the marker centres.
    guide = panel.get("guide")
    if guide:
        gx = [g[0] for g in guide]
        gv = [g[1] for g in guide]
        points = [p for p in points if abs(p[1] - np.interp(p[0], gx, gv)) <= panel["tol"]]
    # Markers of the other configuration that sit on the wanted curve where
    # the two cross, named one by one in the entry.
    for dx, dv in panel.get("drop", []):
        points = [p for p in points if not (abs(p[0] - dx) < 0.005 and abs(p[1] - dv) < 0.001)]
    points.sort()
    return points, rx, ry


def render(panel: dict, fig: dict, points: list[tuple[float, float]]) -> str:
    lines = [
        f"# {panel['title']}",
        f"# Source: {fig['source']} {fig['url']}",
        f"# {fig['figure']}, PDF page {fig['pdf_page']}. {fig['conditions']}",
        "# Marker centres read by tools/fm_tables/figures.py (entry "
        f"{panel['id']} in figures.json).",
        f"{panel['column']},value,status,page",
    ]
    dx, dv = panel.get("decimals", [2, 3])
    for a, b in points:
        lines.append(f"{a:.{dx}f},{b:.{dv}f},figure,{fig['pdf_page']}")
    return "\n".join(lines) + "\n"


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--pdf-dir", type=Path, required=True, help="folder with the NTRS PDFs")
    ap.add_argument("--only", help="read only the panel with this id")
    ap.add_argument("--write", action="store_true", help="write the CSVs under data/fm")
    ap.add_argument("--check", action="store_true", help="fail if a CSV in the repo differs")
    args = ap.parse_args()

    figures = json.loads((HERE / "figures.json").read_text())["figures"]
    bad = 0
    for fig in figures:
        if args.only and not any(p["id"] == args.only for p in fig["panels"]):
            continue
        ink = page_image(args.pdf_dir / fig["pdf"], fig["pdf_page"], fig.get("image", 0))
        for panel in fig["panels"]:
            if args.only and panel["id"] != args.only:
                continue
            points, rx, ry = read_panel(ink, panel)
            text = render(panel, fig, points)
            out = REPO / panel["out"]
            print(f"{panel['id']}: {len(points)} points, calibration residual "
                  f"{rx:.3g} / {ry:.3g} -> {panel['out']}")
            want = panel.get("count")
            if want is not None and len(points) != want:
                print(f"  expected {want} points")
                bad += 1
            if args.write:
                out.parent.mkdir(parents=True, exist_ok=True)
                out.write_text(text)
            elif args.check:
                if not out.exists() or out.read_text() != text:
                    print("  differs from the file in the repository")
                    bad += 1
            else:
                sys.stdout.write(text)
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
