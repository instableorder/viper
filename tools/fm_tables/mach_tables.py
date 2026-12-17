#!/usr/bin/env python3
"""Mach tables of the aerodynamic model from the digitized wind tunnel curves.

    mach_tables.py data/fm [--check]

Reads the curves in data/fm/cr3053 and data/fm/tp3355 (see their README
files) and writes four tables in data/fm/estimated:

  mach_lift_ratio.csv  lift at a Mach number divided by low-speed lift at the
                       same angle from zero lift, by angle and Mach number
  mach_alpha0.csv      change of the zero-lift angle with Mach number
  mach_xac.csv         aft movement of the aerodynamic centre with Mach number
  mach_drag_reynolds.csv  skin friction correction of the TP-3355 tunnel drag
                       to flight Reynolds number (used by the drag fit of
                       viper_fm_tunnel_report)

Rule (decision DR-45): the low-speed base of the model stays NASA TP-1538.
The newer tunnel data sits about 1.3 deg higher in zero-lift angle and 0.04 c
further forward in aerodynamic centre than TP-1538 already at low speed, for
no established reason, so no absolute value of the newer data goes into the
model. Only the change from the newer data's own low-speed curve (CR-3053
figure 1-52) to its Mach 0.9, 1.2 and 1.6 curves is used.

Every number is a ratio or difference of figure readings, so the rows have
status "estimated" and a basis that names the figures. Nothing here is
adjusted to a flight test number or a validation row.

--check fails if the files in the repository differ from a fresh run (CI).
"""
from __future__ import annotations

import csv
import math
import sys
from pathlib import Path

URL = "https://github.com/instableorder/viper/blob/main/tools/fm_tables/mach_tables.py"

# The base model (TP-1538 with the flap increments of the model, no Mach
# tables) at the flap settings of the tunnel runs: zero-lift angle in deg.
# From viper_fm_tunnel_report with every Mach number set to 0.3; they do not
# depend on the tables this tool writes. The aerodynamic centre of the base
# is 0.31 c at all three settings, so it drops out of the differences.
BASE_ALPHA0 = {"lef25": -0.47, "clean": -1.42, "lef-2_tef-2": -1.28}

# Skin friction, tunnel to flight (TP-3355 only: its model scale, Reynolds
# number, transition strips and wetted areas are published). Model wetted
# area in ft2 and reference length in inches per component (TP-3355 table
# II(b)), model reference area 1.333 ft2, tunnel at 2.0e6 per foot with fully
# turbulent flow (transition strips). Flight: the 1/15 lengths at full scale,
# standard atmosphere at 11 km. Turbulent flat plate with the compressibility
# factor, Cf = 0.455 / (log10 Re)^2.58 / (1 + 0.144 M^2)^0.65 (Raymer,
# Aircraft Design: A Conceptual Approach, eq. 12.27); no form factors, so the
# correction is on the small side.
TP3355_PARTS = [(3.448, 38.013), (1.516, 9.056), (0.568, 4.725), (0.572, 5.470),
                (0.136, 3.321)]
TP3355_SREF = 1.333
TP3355_SCALE = 15.0
TUNNEL_RE_PER_FT = 2.0e6
FLIGHT_RE_PER_M_PER_MACH = 0.3648 * 295.07 / 1.4216e-5  # 11 km: density, sound speed, viscosity


def friction(reynolds: float, mach: float) -> float:
    return 0.455 / math.log10(reynolds) ** 2.58 / (1.0 + 0.144 * mach * mach) ** 0.65


def reynolds_correction(mach: float) -> float:
    """CD of the tunnel model minus CD at flight Reynolds number."""
    total = 0.0
    for wetted, length_in in TP3355_PARTS:
        tunnel = TUNNEL_RE_PER_FT * length_in / 12.0
        flight = FLIGHT_RE_PER_M_PER_MACH * mach * TP3355_SCALE * length_in * 0.0254
        total += wetted / TP3355_SREF * (friction(tunnel, mach) - friction(flight, mach))
    return total


ALPHAS = [-4.0, -2.0, 0.0, 2.0, 4.0, 6.0, 8.0, 10.0, 12.5, 15.0, 20.0]
SLOPE_RANGE = 4.5  # deg: points used for slope and zero-lift angle
CM_RANGE = 0.6     # CL: points used for dCm/dCL


def read(path: Path) -> tuple[list[float], list[float]]:
    rows = [ln for ln in path.read_text().splitlines() if ln and not ln.startswith("#")]
    data = list(csv.DictReader(rows))
    key = next(iter(data[0].keys()))
    return [float(r[key]) for r in data], [float(r["value"]) for r in data]


def line(x: list[float], y: list[float]) -> tuple[float, float]:
    """Least-squares slope and value at x = 0."""
    n = len(x)
    sx, sy = sum(x), sum(y)
    sxx = sum(a * a for a in x)
    sxy = sum(a * b for a, b in zip(x, y))
    slope = (n * sxy - sx * sy) / (n * sxx - sx * sx)
    return slope, (sy - slope * sx) / n


def interp(at: float, x: list[float], y: list[float]) -> float:
    for i in range(len(x) - 1):
        if x[i] <= at <= x[i + 1]:
            t = (at - x[i]) / (x[i + 1] - x[i])
            return y[i] + t * (y[i + 1] - y[i])
    raise ValueError(f"{at} outside the curve")


class Lift:
    def __init__(self, path: Path):
        self.alpha, self.cl = read(path)
        pts = [(a, c) for a, c in zip(self.alpha, self.cl) if abs(a) <= SLOPE_RANGE]
        self.slope, at0 = line([p[0] for p in pts], [p[1] for p in pts])
        self.alpha0 = -at0 / self.slope

    def covers(self, from_zero: float) -> bool:
        return self.alpha[0] <= from_zero + self.alpha0 <= self.alpha[-1]

    def at(self, from_zero: float) -> float:
        """CL at an angle measured from the curve's own zero-lift angle."""
        return interp(from_zero + self.alpha0, self.alpha, self.cl)


def centre(path: Path, ref: float) -> float:
    """Aerodynamic centre (fraction of chord) from Cm against CL."""
    cl, cm = read(path)
    pts = [(a, b) for a, b in zip(cl, cm) if abs(a) <= CM_RANGE]
    slope, _ = line([p[0] for p in pts], [p[1] for p in pts])
    return ref - slope


def build(fm: Path) -> dict[str, str]:
    low = Lift(fm / "cr3053/fig1_52_lift.csv")
    m09 = Lift(fm / "cr3053/fig3_78_lift.csv")
    m12 = Lift(fm / "cr3053/fig3_82_lift.csv")
    m16 = Lift(fm / "tp3355/fig30_lift.csv")
    summary_m, summary_cla = read(fm / "tp3355/fig31_cla.csv")

    def ratios(curve: Lift) -> list[float]:
        out: list[float] = []
        for a in ALPHAS:
            if abs(a) <= 4.0:  # small lift: single readings are too coarse for a ratio
                out.append(curve.slope / low.slope)
            elif curve.covers(a) and low.covers(a):
                out.append(curve.at(a) / low.at(a))
            else:
                out.append(out[-1])  # beyond the measured curve: last ratio held
        return out

    r09, r12, r16 = ratios(m09), ratios(m12), ratios(m16)
    # Mach 0.8 between the base (Mach 0.6) and the Mach 0.9 curve: share of
    # the rise given by the Prandtl-Glauert factor 1/sqrt(1 - M^2).
    pg = lambda m: 1.0 / (1.0 - m * m) ** 0.5  # noqa: E731
    share = (pg(0.8) - pg(0.6)) / (pg(0.9) - pg(0.6))
    columns: list[tuple[float, list[float], str]] = [
        (0.6, [1.0] * len(ALPHAS), "TP-1538 data used unchanged up to Mach 0.6 (DR-07)"),
        (0.8, [1.0 + share * (r - 1.0) for r in r09],
         f"between Mach 0.6 and the Mach 0.9 value, {share:.2f} of the rise (Prandtl-Glauert "
         "factor; assumption for the shape between the two)"),
        (0.9, r09, "CL of CR-3053 fig 3-78 (Mach 0.90) over CL of fig 1-52 (Mach 0.20) at the "
                   "same angle from zero lift; up to 4 deg the ratio of the lift-curve slopes"),
        (1.2, r12, "CL of CR-3053 fig 3-82 (Mach 1.20) over CL of fig 1-52 (Mach 0.20) at the "
                   "same angle from zero lift; up to 4 deg the ratio of the lift-curve slopes"),
        (1.6, r16, "CL of TP-3355 fig 30 (Mach 1.60) over CL of CR-3053 fig 1-52 (Mach 0.20) at "
                   "the same angle from zero lift; up to 4 deg the ratio of the slopes; the curve "
                   "ends near 9.5 deg, last ratio held above"),
    ]
    cla16 = summary_cla[summary_m.index(1.6)]
    for m, cla in zip(summary_m, summary_cla):
        if m > 1.6:
            columns.append((m, [r * cla / cla16 for r in r16],
                            f"Mach 1.60 column times the lift-curve slope at Mach {m:g} over "
                            "that at Mach 1.60 (TP-3355 fig 31)"))

    lift = [
        "# mach_lift_ratio: static lift (CZ) at a Mach number over the low-speed value, by "
        "angle of attack and Mach number. Ratios of public wind tunnel curves (NASA CR-3053 "
        "volume 2 https://ntrs.nasa.gov/citations/19790003895 and TP-3355 "
        "https://ntrs.nasa.gov/citations/19930022544, digitized in data/fm/cr3053 and "
        f"data/fm/tp3355). Generated by tools/fm_tables/mach_tables.py ({URL}); do not edit.",
        "alpha_deg,mach,value,page,status,basis",
    ]
    for i, a in enumerate(ALPHAS):
        for m, col, basis in columns:
            lift.append(f'{a:g},{m:g},{col[i]:.4f},,estimated,"{basis}"')

    # Zero-lift angle: change from the newer data's low-speed curve, less the
    # change the base model already has between the two flap settings.
    def shift(curve: Lift, setting: str) -> float:
        return (curve.alpha0 - low.alpha0) - (BASE_ALPHA0[setting] - BASE_ALPHA0["lef25"])

    why = ("zero-lift angle of {} less that of CR-3053 fig 1-52 (Mach 0.20, LEF 25), less the "
           "change of the base model between the two flap settings")
    alpha0 = [
        "# mach_alpha0: change of the zero-lift angle of attack with Mach number, deg, added "
        "to the angle at which the static lift tables are read. Differences of public wind "
        "tunnel curves (NASA CR-3053 volume 2 https://ntrs.nasa.gov/citations/19790003895 and "
        "TP-3355 https://ntrs.nasa.gov/citations/19930022544). Generated by "
        f"tools/fm_tables/mach_tables.py ({URL}); do not edit.",
        "mach,value,page,status,basis",
        '0,0.00,,estimated,"TP-1538 data used unchanged up to Mach 0.6 (DR-07)"',
        '0.6,0.00,,estimated,"TP-1538 data used unchanged up to Mach 0.6 (DR-07)"',
        f'0.9,{shift(m09, "clean"):.2f},,estimated,"{why.format("CR-3053 fig 3-78 (Mach 0.90)")}"',
        f'1.2,{shift(m12, "clean"):.2f},,estimated,"{why.format("CR-3053 fig 3-82 (Mach 1.20)")}"',
        f'1.6,{shift(m16, "lef-2_tef-2"):.2f},,estimated,'
        f'"{why.format("TP-3355 fig 30 (Mach 1.60, LEF -2, TEF -2)")}; held above Mach 1.6"',
    ]

    c_low = centre(fm / "cr3053/fig1_52_cm.csv", 0.35)
    why = ("aerodynamic centre from dCm/dCL of {} less that of CR-3053 fig 1-52 (Mach 0.20); "
           "the base model has the same centre at both flap settings")
    xac = [
        "# mach_xac: aft shift of the aerodynamic centre (fraction of mac), applied as Cm += "
        "CZ * dx. Differences of public wind tunnel curves (NASA CR-3053 volume 2 "
        "https://ntrs.nasa.gov/citations/19790003895 and TP-3355 "
        "https://ntrs.nasa.gov/citations/19930022544). Generated by "
        f"tools/fm_tables/mach_tables.py ({URL}); do not edit.",
        "mach,value,page,status,basis",
        '0,0.000,,estimated,"TP-1538 data used unchanged up to Mach 0.6 (DR-07)"',
        '0.6,0.000,,estimated,"TP-1538 data used unchanged up to Mach 0.6 (DR-07)"',
    ]
    for m, f, ref, name in ((0.9, "cr3053/fig3_78_cm.csv", 0.25, "CR-3053 fig 3-78 (Mach 0.90)"),
                            (1.2, "cr3053/fig3_82_cm.csv", 0.25, "CR-3053 fig 3-82 (Mach 1.20)"),
                            (1.6, "tp3355/fig30_cm.csv", 0.35, "TP-3355 fig 30 (Mach 1.60)")):
        tail = "; held above Mach 1.6 (no pitching moment data there)" if m == 1.6 else ""
        xac.append(f'{m:g},{centre(fm / f, ref) - c_low:.3f},,estimated,'
                   f'"{why.format(name)}{tail}"')

    reynolds = [
        "# mach_drag_reynolds: drag coefficient of the NASA TP-3355 tunnel model "
        "(https://ntrs.nasa.gov/citations/19930022544) minus the same at flight Reynolds "
        "number, subtracted from the tunnel drag before it is compared with the model. "
        f"Generated by tools/fm_tables/mach_tables.py ({URL}); do not edit.",
        "mach,value,page,status,basis",
    ]
    for m in summary_m:
        reynolds.append(
            f'{m:g},{reynolds_correction(m):.4f},,estimated,"turbulent flat-plate skin friction '
            "with compressibility factor (Raymer eq. 12.27) on the wetted areas and lengths of "
            "TP-3355 table II(b): tunnel at 2.0e6 per foot, 1/15 scale, against full scale at "
            '11 km standard atmosphere; no form factors"')

    return {
        "estimated/mach_drag_reynolds.csv": "\n".join(reynolds) + "\n",
        "estimated/mach_lift_ratio.csv": "\n".join(lift) + "\n",
        "estimated/mach_alpha0.csv": "\n".join(alpha0) + "\n",
        "estimated/mach_xac.csv": "\n".join(xac) + "\n",
    }


def main() -> int:
    if len(sys.argv) < 2:
        print(__doc__)
        return 2
    fm = Path(sys.argv[1])
    check = "--check" in sys.argv[2:]
    bad = 0
    for name, text in build(fm).items():
        path = fm / name
        if check:
            if not path.exists() or path.read_text() != text:
                print(f"FAIL: {path} differs from tools/fm_tables/mach_tables.py output")
                bad += 1
        else:
            path.write_text(text)
            print(f"wrote {path}")
    if check and not bad:
        print("PASS: Mach tables match the digitized curves")
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
