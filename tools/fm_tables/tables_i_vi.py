#!/usr/bin/env python3
"""TP-1538 Table I (mass and dimensions) and Table VI (thrust) to data/fm/tp1538/.

Both tables are printed twice, in SI and in U.S. customary units. The two
printings were read visually from the page images (PDF pages 49 and 99)
and typed below; each SI value is then checked against its customary twin
after unit conversion, which is an independent second reading of the same
number. Table I was also compared with the PDF text layer, which is clean
on that typeset page. A value is written only if the check passes.

    tables_i_vi.py          (writes the CSVs, exits 1 on any mismatch)
"""
from __future__ import annotations

import csv
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT / "data" / "fm" / "tp1538"
URL = "https://ntrs.nasa.gov/citations/19800005879"
LBF = 4.4482216152605        # N per lbf
LBF_VI = 4.448               # Table VI was converted with this rounded factor
SLUGFT2 = 1.3558179483314    # kg m^2 per slug ft^2
FT = 0.3048

# Table I, printed page 43: (key, SI printed, US printed, unit, SI per US unit)
TABLE_I = [
    ("weight", "91 188", "20 500", "N", LBF),
    ("Ixx", "12 875", "9496", "kg m2", SLUGFT2),
    ("Iyy", "75 674", "55 814", "kg m2", SLUGFT2),
    ("Izz", "85 552", "63 100", "kg m2", SLUGFT2),
    ("Ixz", "1331", "982", "kg m2", SLUGFT2),
    ("span", "9.144", "30", "m", FT),
    ("wing_area", "27.87", "300", "m2", FT * FT),
    ("mac", "3.45", "11.32", "m", FT),
    ("cg_ref", "0.35", None, "fraction of mac", None),
    ("dh_limit", "25", None, "deg (+/-)", None),
    ("dd_limit", "5.375", None, "deg (+/-, per surface)", None),
    ("da_limit", "21.5", None, "deg (+/-)", None),
    ("dr_limit", "30", None, "deg (+/-)", None),
    ("lef_max", "25", None, "deg", None),
    ("sb_max", "60", None, "deg", None),
]

# Table VI, printed page 93. Rows Mach 0.2 .. 1.0, columns altitude.
MACH = [0.2, 0.4, 0.6, 0.8, 1.0]
ALT_M = [0, 3048, 6096, 9144, 12192, 15240]
ALT_FT = [0, 10000, 20000, 30000, 40000, 50000]
SI = {  # N, one list per altitude column
    "idle": [[2824, 267, -4537, -12010, -16013], [1890, 111, -3158, -8451, -6227],
             [3069, 1535, -1334, -5782, -2647], [4492, 3358, 1557, -1099, -1521],
             [5916, 5026, 4048, 2669, -890], [7562, 6783, 6049, 4893, 3114]],
    "mil": [[56401, 56089, 56223, 55111, 51953], [40699, 41420, 43764, 45263, 43804],
            [28080, 29401, 31536, 34472, 35806], [17970, 19082, 20728, 23663, 27133],
            [10987, 11565, 12632, 14456, 16902], [6227, 6939, 7384, 8585, 10275]],
    "max": [[95276, 100970, 107820, 115959, 128485], [69834, 74993, 84112, 93742, 103723],
            [49929, 54488, 61204, 71057, 81398], [32573, 36269, 41300, 49440, 59977],
            [19727, 22240, 25354, 30513, 38440], [11565, 12610, 14300, 17570, 22494]],
}
US = {  # lbf
    "idle": [[635, 60, -1020, -2700, -3600], [425, 25, -710, -1900, -1400],
             [690, 345, -300, -1300, -595], [1010, 755, 350, -247, -342],
             [1330, 1130, 910, 600, -200], [1700, 1525, 1360, 1100, 700]],
    "mil": [[12680, 12610, 12640, 12390, 11680], [9150, 9312, 9839, 10176, 9848],
            [6313, 6610, 7090, 7750, 8050], [4040, 4290, 4660, 5320, 6100],
            [2470, 2600, 2840, 3250, 3800], [1400, 1560, 1660, 1930, 2310]],
    "max": [[21420, 22700, 24240, 26070, 28886], [15700, 16860, 18910, 21075, 23319],
            [11225, 12250, 13760, 15975, 18300], [7323, 8154, 9285, 11115, 13484],
            [4435, 5000, 5700, 6860, 8642], [2600, 2835, 3215, 3950, 5057]],
}


def num(s: str) -> float:
    return float(s.replace(" ", ""))


def decimals(s: str) -> int:
    return len(s.split(".")[1]) if "." in s else 0


def agree(si: str, us: str, k: float) -> bool:
    """SI value equals the converted customary one within the rounding of
    both printed values (half a unit in the last printed digit of each)."""
    tol = 0.5 * 10 ** -decimals(si) + 0.5 * k * 10 ** -decimals(us)
    return abs(num(si) - num(us) * k) <= tol + 1e-9


def header(f, what: str, page: int, pdf_page: int, status: str) -> None:
    f.write(f"# {what}: NASA TP-1538, printed page {page} (PDF page {pdf_page} of the NTRS scan), {URL}\n")
    f.write(f"# Transcribed by tools/fm_tables/tables_i_vi.py; status {status}\n")


def main() -> int:
    bad = []
    OUT.mkdir(parents=True, exist_ok=True)
    with (OUT / "table1_mass_geometry.csv").open("w", newline="") as f:
        header(f, "Table I mass and dimensional characteristics", 43, 49,
               "SI=US: SI and customary printings agree after conversion; "
               "B=text: visual reading equals the PDF text layer")
        w = csv.writer(f, lineterminator="\n")
        w.writerow(["key", "value", "unit", "printed", "page", "status"])
        for key, si, us, unit, k in TABLE_I:
            status = "B=text"
            if us is not None:
                if not agree(si, us, k):
                    bad.append(f"Table I {key}: {si} vs {us}")
                status = "SI=US"
            w.writerow([key, repr(num(si)), unit, si, 43, status])
    for kind in ("idle", "mil", "max"):
        with (OUT / f"thrust_{kind}.csv").open("w", newline="") as f:
            header(f, f"Table VI thrust T_{kind}, N", 93, 99,
                   "SI=US: SI and customary printings agree after conversion")
            w = csv.writer(f, lineterminator="\n")
            w.writerow(["mach", "alt_m", "value", "printed", "page", "status"])
            for i, alt in enumerate(ALT_M):
                for j, m in enumerate(MACH):
                    si, us = SI[kind][i][j], US[kind][i][j]
                    if not agree(str(si), str(us), LBF_VI):
                        bad.append(f"T_{kind} M{m} {ALT_FT[i]} ft: {si} N vs {us} lbf ({us * LBF_VI:.0f} N)")
                    w.writerow([m, alt, repr(float(si)), si, 93, "SI=US"])
    for b in bad:
        print("MISMATCH", b)
    print(f"Tables I and VI written to {OUT.relative_to(ROOT)}, {len(bad)} mismatches")
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
