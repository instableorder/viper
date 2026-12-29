#!/usr/bin/env python3
"""Compare two runs of `viper --views` (README.md): the pictures, and what the GPU took for them.

  compare_views.py BEFORE AFTER [--sheet OUT.jpg]

Prints every view that both have, the most changed first: how far apart the pictures are (of 255
levels), and the milliseconds of the clouds and of the whole frame, before and after. --sheet: the
most changed ones side by side, with the difference. Exit 1 if a picture has changed.
"""

import argparse
import json
import sys
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw

# Two runs of one build stay under these: single pixels of thin far clouds are hit or missed.
MOST_MEAN = 0.3  # levels
MOST_SHARE = 0.01  # of the pixels, over 2 levels apart

SHEET_ROWS = 8
SHEET_WIDTH = 640


def picture(path: Path) -> np.ndarray:
    return np.asarray(Image.open(path).convert("RGB"), np.int16)


def times(run: Path) -> dict[str, tuple[float, float]]:
    """Of each view, the median ms of the clouds and of the frame."""
    rows = run / "rows.jsonl"
    result = {}
    for line in rows.read_text().splitlines() if rows.exists() else []:
        row = json.loads(line)
        clouds = sum(p["median_ms"] for p in row["passes"] if p["name"].startswith("clouds"))
        result[row["camera"]["name"]] = (clouds, row["total"]["median_ms"])
    return result


def sheet(names: list[str], before: Path, after: Path) -> Image.Image:
    rows = []
    for name in names:
        a, b = picture(before / f"{name}.png"), picture(after / f"{name}.png")
        apart = np.clip(np.abs(a - b).max(axis=2) * 8, 0, 255)
        three = [a, b, np.repeat(apart[..., None], 3, axis=2)]
        height = SHEET_WIDTH * a.shape[0] // a.shape[1]
        row = Image.new("RGB", (3 * SHEET_WIDTH, height))
        for i, pixels in enumerate(three):
            small = Image.fromarray(pixels.astype(np.uint8)).resize((SHEET_WIDTH, height))
            row.paste(small, (i * SHEET_WIDTH, 0))
        ImageDraw.Draw(row).text((6, 4), f"{name}: before, after, 8 x the difference", fill="red")
        rows.append(row)
    result = Image.new("RGB", (3 * SHEET_WIDTH, sum(r.height for r in rows)))
    y = 0
    for row in rows:
        result.paste(row, (0, y))
        y += row.height
    return result


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("before", type=Path)
    parser.add_argument("after", type=Path)
    parser.add_argument("--sheet", type=Path)
    args = parser.parse_args()

    names = sorted(p.stem for p in args.after.glob("*.png") if (args.before / p.name).exists())
    if not names:
        print(f"no view is in both {args.before} and {args.after}", file=sys.stderr)
        return 2
    apart = {}
    for name in names:
        a = picture(args.before / f"{name}.png")
        b = picture(args.after / f"{name}.png")
        if a.shape != b.shape:
            print(f"{name}: not the same size", file=sys.stderr)
            return 2
        d = np.abs(a - b)
        apart[name] = (float(d.mean()), float((d.max(axis=2) > 2).mean()), int(d.max()))
    names.sort(key=lambda n: apart[n], reverse=True)

    ms_before, ms_after = times(args.before), times(args.after)
    nothing = (float("nan"), float("nan"))
    changed = 0
    print(f"{'view':28} {'mean':>6} {'over 2':>8} {'most':>5}   clouds ms        frame ms")
    for name in names:
        mean, share, most = apart[name]
        has_changed = mean > MOST_MEAN or share > MOST_SHARE
        changed += has_changed
        b, a = ms_before.get(name, nothing), ms_after.get(name, nothing)
        print(f"{name:28} {mean:6.2f} {100 * share:7.2f}% {most:5d}   {b[0]:5.2f} -> {a[0]:5.2f}   "
              f"{b[1]:5.2f} -> {a[1]:5.2f}{'   changed' if has_changed else ''}")
    print(f"{changed} of {len(names)} views have changed")
    if args.sheet:
        sheet(names[:SHEET_ROWS], args.before, args.after).save(args.sheet, quality=90)
    return 1 if changed else 0


if __name__ == "__main__":
    sys.exit(main())
