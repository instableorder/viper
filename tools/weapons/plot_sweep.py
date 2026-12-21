#!/usr/bin/env python3
"""plot_sweep.py — turn a viper_wpn_sweep CSV into charts (W08 P2).

Reads the CSV a sweep wrote (--csv) and charts the reach against the target
aspect, one line per shooter altitude — the picture the plan's "Sweep tool"
section asks for. A convenience for reading a sweep by eye; it is NOT part of
CI (the plan says so), and it adds no dependency that can break a build.

    plot_sweep.py sweep.csv [--out DIR] [--field r_max_m]

--field picks which boundary to chart: r_max_m (the default, the straight-target
reach), r_no_escape_m (the evading-target reach) or r_min_m (the fuze floor). A
NaN boundary — "no boundary within the search range", the straddle guard's
honest answer for a round with no finite reach — plots as a gap in the line,
never as zero. A missing or empty cell (a partial, hand-edited CSV) plots as
a gap too, never a crash.

If the CSV sweeps more than one (shooter speed, target speed) pair, "one line
per altitude" is ambiguous across pairs, so the script writes one chart per
pair, each still one line per altitude.

matplotlib is optional. When it is not installed the script prints the table it
would have plotted (aspect rows against altitude columns, NaN as nan) and exits
0 — a missing plot dependency is never a failure. The table-only path needs
nothing beyond the standard library.
"""
from __future__ import annotations

import argparse
import csv
import os
import sys

# The reach columns the chart can be driven from, in --field order.
REACH_FIELDS = ("r_max_m", "r_no_escape_m", "r_min_m")


def read_rows(path):
    """Read the sweep CSV into a list of dicts (keys are the header names)."""
    with open(path, newline="", encoding="utf-8") as fh:
        return list(csv.DictReader(fh))


def group_pairs(rows):
    """The distinct (shooter_speed, target_speed) pairs, in first-seen order."""
    pairs = []
    for row in rows:
        key = (row["shooter_speed_ms"], row["target_speed_ms"])
        if key not in pairs:
            pairs.append(key)
    return pairs


def sorted_levels(rows, column):
    """The distinct values of a column, numeric when they all parse as numbers."""
    values = []
    for row in rows:
        if row[column] not in values:
            values.append(row[column])
    try:
        return sorted(values, key=float)
    except ValueError:
        return sorted(values)


def cell(rows, aspect, alt, field):
    """The reach value for one (aspect, altitude); None when no row carries it."""
    for row in rows:
        if row["aspect_deg"] == aspect and row["shooter_alt_m"] == alt:
            return row[field]
    return None


def to_float(value):
    """A CSV cell as a float. A missing (None), empty or unparseable cell is
    NaN — a gap in the chart, like a NaN boundary — never a crash: the plot
    path stays as tolerant of a partial CSV as the table path."""
    if value is None:
        return float("nan")
    try:
        return float(value)
    except ValueError:
        return float("nan")


def print_table(rows, aspects, alts, field):
    """The dependency-free fallback: the table the chart would have drawn."""
    width = max(10, len(field) + 2)
    header = "aspect\\alt".ljust(12) + "".join(alt.rjust(width) for alt in alts)
    print(header)
    for aspect in aspects:
        line = aspect.ljust(12)
        for alt in alts:
            value = cell(rows, aspect, alt, field)
            line += (value if value is not None else "-").rjust(width)
        print(line)


def plot(rows, pairs, aspects, alts, field, out_dir, base):
    """Write one chart per (shooter speed, target speed) pair; True on success."""
    try:
        import matplotlib

        matplotlib.use("Agg")  # headless: write files, never open a window
        import matplotlib.pyplot as plt
    except ImportError:
        return False

    for shooter_speed, target_speed in pairs:
        sub = [r for r in rows
               if r["shooter_speed_ms"] == shooter_speed and r["target_speed_ms"] == target_speed]
        fig, ax = plt.subplots(figsize=(8, 5))
        for alt in alts:
            xs = [to_float(a) for a in aspects]
            ys = [to_float(cell(sub, a, alt, field)) for a in aspects]  # missing/NaN -> gaps
            ax.plot(xs, ys, marker="o", label=f"alt {alt} m")
        ax.set_xlabel("target aspect (deg): 0 head-on, 90 beam, 180 tail-on")
        ax.set_ylabel(field.replace("_", " "))
        ax.set_title(f"{field} against target aspect (shooter {shooter_speed} m/s, "
                     f"target {target_speed} m/s)")
        ax.grid(True, alpha=0.3)
        ax.legend()
        fig.tight_layout()
        suffix = "" if len(pairs) == 1 else f"_spd{shooter_speed}_tgt{target_speed}"
        path = os.path.join(out_dir, f"{base}{suffix}.png")
        fig.savefig(path, dpi=120)
        plt.close(fig)
        print(f"wrote {path}")
    return True


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("csv", help="the CSV a viper_wpn_sweep run wrote (--csv)")
    parser.add_argument("--out", default=None, help="output directory (default: next to the CSV)")
    parser.add_argument("--field", default="r_max_m", choices=REACH_FIELDS,
                        help="which reach boundary to chart (default r_max_m)")
    args = parser.parse_args()

    if not os.path.isfile(args.csv):
        print(f"plot_sweep.py: no such file: {args.csv}", file=sys.stderr)
        return 2

    rows = read_rows(args.csv)
    if not rows:
        print(f"plot_sweep.py: {args.csv} has no data rows", file=sys.stderr)
        return 2
    for column in ("aspect_deg", "shooter_alt_m", "shooter_speed_ms", "target_speed_ms", args.field):
        if column not in rows[0]:
            print(f"plot_sweep.py: {args.csv} has no column '{column}'", file=sys.stderr)
            return 2

    aspects = sorted_levels(rows, "aspect_deg")
    alts = sorted_levels(rows, "shooter_alt_m")
    pairs = group_pairs(rows)

    out_dir = args.out if args.out is not None else (os.path.dirname(os.path.abspath(args.csv)) or ".")
    base = os.path.splitext(os.path.basename(args.csv))[0]

    if not plot(rows, pairs, aspects, alts, args.field, out_dir, base):
        # matplotlib is not available: print the table the chart would have drawn.
        print("matplotlib is not installed; printing the table instead of the chart "
              "(pip install matplotlib to get the PNG).")
        print(f"\n{args.field} (rows: target aspect, columns: shooter altitude)\n")
        print_table(rows, aspects, alts, args.field)
    return 0


if __name__ == "__main__":
    sys.exit(main())