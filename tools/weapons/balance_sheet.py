#!/usr/bin/env python3
"""balance_sheet.py — one page per weapon from viper_wpn_sweep CSVs (W18).

Reach by altitude and aspect, time of flight, end speed, turn capability at the
end, and the seeker parameters that set the lock ranges. A reading tool for the
owner; not part of CI. All weapon values are fictional tuning values.

The sweep CSV does not name its weapon, so the file name does: <codename>.csv.

Reach caveats, from launch_zone (game/weapons/src/flyout.cpp): r_no_escape
equals r_max at head-on and tail-on aspects by design — the escape axis
vanishes when the target flies along the line of sight. At beam aspects the
predictor often reaches no boundary inside its bracket (NaN): a level launch
state cannot turn onto a crossing target in the predictor's fixed steps.
Read a NaN reach as "no finite reach in the search range", not as zero.

    viper_wpn_sweep kestrel --csv out/kestrel.csv
    balance_sheet.py out/kestrel.csv [more.csv ...] [--data-dir data/weapons]
"""
from __future__ import annotations

import argparse
import csv
import math
import sys
from pathlib import Path

REACH_TABLES = (
    ("r_max_m", "Reach against a straight target, km (r_max)"),
    ("r_no_escape_m", "No-escape reach, km (r_no_escape)"),
    ("r_min_m", "Minimum range, km (r_min)"),
)
SWEEP_COLUMNS = {
    "shooter_alt_m", "shooter_speed_ms", "aspect_deg", "target_speed_ms",
    "r_min_m", "r_no_escape_m", "r_max_m", "fly_range_m", "time_s", "end_speed_ms",
}

COMMON_SEEKER_KEYS = (
    "seeker", "field_of_view", "gimbal_limit", "track_rate_limit",
    "max_off_boresight", "lock_time", "memory_time", "run_time", "target_categories",
)
IR_KEY_PREFIX = "ir_"
RADAR_KEY_PREFIX = "radar_"
RADAR_EXTRA_KEYS = ("activation_range", "search_half_angle", "search_time")


def read_sweep(path: Path) -> list[dict[str, str]]:
    with path.open(newline="", encoding="utf-8") as fh:
        reader = csv.DictReader(fh)
        missing = SWEEP_COLUMNS - set(reader.fieldnames or ())
        if missing:
            raise ValueError(f"{path}: not a sweep CSV, missing {', '.join(sorted(missing))}")
        rows = list(reader)
    if not rows:
        raise ValueError(f"{path}: no rows")
    return rows


def read_weapon(path: Path) -> dict[str, tuple[str, str]]:
    """key -> (value, unit) from a weapon.csv, comment lines skipped."""
    with path.open(newline="", encoding="utf-8") as fh:
        rows = csv.DictReader(line for line in fh if not line.startswith("#"))
        return {row["key"]: (row["value"], row["unit"]) for row in rows}


def number(text: str) -> float:
    try:
        return float(text)
    except (TypeError, ValueError):
        return math.nan


def fmt(value: float, scale: float = 1.0, digits: int = 1) -> str:
    return "-" if math.isnan(value) else f"{value / scale:.{digits}f}"


def levels(rows: list[dict[str, str]], column: str) -> list[str]:
    return sorted({row[column] for row in rows}, key=number)


def print_table(title: str, rows: list[dict[str, str]], cell) -> None:
    alts = levels(rows, "shooter_alt_m")
    by_point = {(row["aspect_deg"], row["shooter_alt_m"]): row for row in rows}
    print(f"\n  {title}")
    print("    aspect \\ alt" + "".join(f"{fmt(number(a), digits=0) + ' m':>14}" for a in alts))
    for aspect in levels(rows, "aspect_deg"):
        cells = []
        for alt in alts:
            row = by_point.get((aspect, alt))
            cells.append(cell(row) if row else "-")
        print(f"    {fmt(number(aspect), digits=0) + ' deg':<12}" + "".join(f"{c:>14}" for c in cells))


def marked(row: dict[str, str], column: str, digits: int) -> str:
    """A fly-out value, starred when it was flown at the target range for lack of an r_max."""
    text = fmt(number(row[column]), digits=digits)
    return text + "*" if math.isnan(number(row["r_max_m"])) else text


def print_flight(rows: list[dict[str, str]]) -> None:
    print_table("Time of flight, s (shot at r_max)", rows, lambda r: marked(r, "time_s", 1))
    print_table("End speed, m/s (shot at r_max)", rows, lambda r: marked(r, "end_speed_ms", 0))
    if any(math.isnan(number(r["r_max_m"])) for r in rows):
        print("    * no finite r_max: flown at the sweep's target range")
    if "g_available" in rows[0]:
        print_table("Turn capability at the end, g (g_available)", rows,
                    lambda r: marked(r, "g_available", 1))
    else:
        print("\n  Turn capability at the end: not in this sweep (no g_available column)")


def print_seeker(weapon: dict[str, tuple[str, str]]) -> None:
    kind = weapon.get("seeker", ("", ""))[1]  # a kind selector: the unit column names it
    keys = list(COMMON_SEEKER_KEYS)
    if kind == "infrared":
        keys += [k for k in weapon if k.startswith(IR_KEY_PREFIX)]
    if kind.startswith("radar") or kind == "anti_radiation":
        keys += RADAR_EXTRA_KEYS
        keys += [k for k in weapon if k.startswith(RADAR_KEY_PREFIX)]
    print("\n  Seeker (lock ranges by aspect and throttle follow from these and the target's")
    print("  signature; the sweep does not compute them)")
    for key in keys:
        if key in weapon:
            value, unit = weapon[key]
            shown = unit if key == "seeker" else f"{value} {unit}"
            print(f"    {key:<30}{shown}".rstrip())


def print_page(codename: str, rows: list[dict[str, str]], weapon: dict[str, tuple[str, str]]) -> None:
    print("=" * 72)
    print(codename.upper())
    print("=" * 72)
    pairs = dict.fromkeys((r["shooter_speed_ms"], r["target_speed_ms"]) for r in rows)
    for shooter_speed, target_speed in pairs:
        subset = [r for r in rows
                  if (r["shooter_speed_ms"], r["target_speed_ms"]) == (shooter_speed, target_speed)]
        print(f"\nShooter {fmt(number(shooter_speed), digits=0)} m/s, "
              f"target {fmt(number(target_speed), digits=0)} m/s "
              "(aspect 0 deg head-on, 180 deg tail-on)")
        for column, title in REACH_TABLES:
            print_table(title, subset, lambda r: fmt(number(r[column]), scale=1000.0))
        print_flight(subset)
    print_seeker(weapon)


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Print one page per weapon from viper_wpn_sweep CSVs named <codename>.csv.")
    parser.add_argument("csv", nargs="+", type=Path, help="sweep CSV, named <codename>.csv")
    parser.add_argument("--data-dir", type=Path, default=Path("data/weapons"),
                        help="weapon data directory (default: data/weapons)")
    args = parser.parse_args()

    try:
        pages = [(path.stem, read_sweep(path), read_weapon(args.data_dir / path.stem / "weapon.csv"))
                 for path in args.csv]
    except (OSError, ValueError, KeyError) as error:
        print(f"balance_sheet: {error}", file=sys.stderr)
        return 2

    for index, page in enumerate(pages):
        if index:
            print("\f")
        print_page(*page)
    return 0


if __name__ == "__main__":
    sys.exit(main())
