#!/usr/bin/env python3
"""Drag of the external stores by a published textbook method (DR-53).

    store_drag.py data/fm [--check]

No measured drag of the F-16 stores is public. This tool estimates the drag
of each store from its dimensions with the component build-up method
of Raymer, "Aircraft Design: A Conceptual Approach", chapter 12 (equation
numbers of the 2nd edition, entered from memory and to be checked against
the printed book). The tank dimensions come from a public outline; the two
missile stores are invented for the game, so their dimensions are the
tuning values in their store files. The equations:

  friction   Cf = 0.455 / (log10 Re)^2.58 / (1 + 0.144 M^2)^0.65  (eq. 12.27)
             on the wetted area, turbulent from the nose
  form       FF = 1 + 60 / f^3 + f / 400, f = length / diameter   (eq. 12.31)
  near wing  Q = 1.3 for a store less than a diameter from the wing,
             1.25 for a wing-tip missile                          (sec. 12.5)
  base       D/q = (0.139 + 0.419 (M - 0.161)^2) A_base below Mach 1,
             (0.064 + 0.042 (M - 3.84)^2) A_base above            (eq. 12.37-38)
  wave       D/q = E * 9 pi / 2 * (A_max / length)^2 at Mach 1.2 and above
             (Sears-Haack body times an efficiency factor, eq. 12.45-46);
             the same at Mach 1.05, half of it at Mach 1.0, none at the
             critical Mach number (the transonic construction of sec. 12.5)

Assumptions, stated in every row of the output:
  - flight Reynolds number of the standard atmosphere at 11 km, the level the
    airframe drag tables use (friction is about 15 % lower at sea level)
  - wave drag efficiency E = 2.0, the middle of Raymer's 1.8 to 2.2 for
    bodies that are not shaped for low wave drag
  - critical Mach number 0.9, where the airframe table starts its rise
  - missiles: wetted area of a cylinder, a flat base of the full diameter
    (motor not burning); the tank has no base
  - not included: missile fins (the missile stores are invented and have no
    fin dimensions), pylons, launchers. The result is therefore on the low
    side; NASA's "Summary of
    External-Store Drag" (Shrout and Kelly 1966, NTRS 19750065530) finds the
    increment of a pylon-mounted single store close to the drag of the
    isolated store below Mach 1.

The tank dimensions are not public either. Its length, diameter and wetted
area come from the outline drawn in NASA TM-87634 figure 7
(stores/tank370_outline.csv), scaled so that the body holds the published
370 US gallons; the tool writes them to the header check of tank370.csv.

Output: data/fm/estimated/store_drag_<store>.csv, drag area D/q in m2 over
Mach, per store on an underwing station (the tip factor is applied at run
time). --check fails if the files in the repository differ (CI).
"""

from __future__ import annotations

import csv
import math
import sys
from pathlib import Path

MACHS = [0.0, 0.3, 0.6, 0.9, 1.0, 1.05, 1.2, 1.6, 2.0, 2.5]
RE_PER_M_PER_MACH = 0.3648 * 295.07 / 1.4216e-5  # 11 km: density, sound speed, viscosity
MIN_MACH_RE = 0.3  # friction below this Mach number uses the Reynolds number of Mach 0.3
E_WAVE = 2.0
MACH_CRITICAL = 0.9
Q_NEAR_WING = 1.3
GALLON_M3 = 0.003785411784
INCH = 0.0254


def constants(path: Path) -> dict[str, float]:
    with path.open() as f:
        rows = csv.DictReader(line for line in f if not line.startswith("#"))
        # Rows with unit "text" (the store's launch weapon) are not numbers.
        return {r["key"]: float(r["value"]) for r in rows if r["unit"] != "text"}


def tank_geometry(fm: Path) -> tuple[float, float, float]:
    """Length, diameter and wetted area (m, m, m2) of the 370 gallon tank."""
    with (fm / "stores" / "tank370_outline.csv").open() as f:
        rows = list(csv.DictReader(line for line in f if not line.startswith("#")))
    x = [float(r["station_in"]) * INCH for r in rows]
    w = [float(r["value"]) * INCH for r in rows]
    volume = sum((x[i + 1] - x[i]) * math.pi / 8.0 * (w[i] ** 2 + w[i + 1] ** 2)
                 for i in range(len(x) - 1))
    wetted = sum((x[i + 1] - x[i]) * math.pi / 2.0 * (w[i] + w[i + 1])
                 for i in range(len(x) - 1))
    scale = (370.0 * GALLON_M3 / volume) ** (1.0 / 3.0)
    return x[-1] * scale, max(w) * scale, wetted * scale * scale


def friction(reynolds: float, mach: float) -> float:
    return 0.455 / math.log10(reynolds) ** 2.58 / (1.0 + 0.144 * mach * mach) ** 0.65


def base(mach: float) -> float:
    if mach < 1.0:
        return 0.139 + 0.419 * (mach - 0.161) ** 2
    return 0.064 + 0.042 * (mach - 3.84) ** 2


def wave(mach: float, a_max: float, length: float) -> float:
    full = E_WAVE * 4.5 * math.pi * (a_max / length) ** 2
    if mach >= 1.05:
        return full
    if mach >= 1.0:
        return full * (0.5 + 0.5 * (mach - 1.0) / 0.05)
    if mach > MACH_CRITICAL:
        return full * 0.5 * (mach - MACH_CRITICAL) / (1.0 - MACH_CRITICAL)
    return 0.0


def drag_area(mach: float, length: float, diameter: float, wetted: float, flat_base: bool) -> float:
    f = length / diameter
    form = 1.0 + 60.0 / f**3 + f / 400.0
    reynolds = RE_PER_M_PER_MACH * max(mach, MIN_MACH_RE) * length
    a_max = math.pi / 4.0 * diameter * diameter
    total = friction(reynolds, mach) * form * Q_NEAR_WING * wetted
    if flat_base:
        total += base(mach) * a_max
    return total + wave(mach, a_max, length)


def build(fm: Path) -> dict[str, str]:
    out: dict[str, str] = {}
    t_len, t_dia, t_wet = tank_geometry(fm)
    stores = []
    for name in ("kestrel", "merlin"):
        k = constants(fm / "stores" / f"{name}.csv")
        stores.append((name, k["length"], k["diameter"], math.pi * k["diameter"] * k["length"],
                       True, f"wetted area of a cylinder of the length and diameter in "
                             f"stores/{name}.csv (invented tuning values), "
                             "flat base of the full diameter, no fins"))
    stores.append(("tank370", t_len, t_dia, t_wet, False,
                   f"length {t_len:.3f} m, diameter {t_dia:.3f} m and wetted area {t_wet:.2f} m2 "
                   "from the outline of NASA TM-87634 figure 7 scaled to 370 US gallons, "
                   "no base, no pylon"))
    for name, length, diameter, wetted, flat_base, what in stores:
        lines = [
            f"# store_drag_{name}: drag area D/q of one store on an underwing station, m2. "
            "Estimated by method (DR-53), not measured: Raymer, Aircraft Design: A Conceptual "
            "Approach, chapter 12 component build-up. Generated by tools/fm_stores/store_drag.py "
            "(method, equations and assumptions in its header), "
            "https://github.com/instableorder/viper/blob/main/tools/fm_stores/store_drag.py",
            "mach,value,page,status,basis",
        ]
        for mach in MACHS:
            value = drag_area(mach, length, diameter, wetted, flat_base)
            basis = (f"turbulent flat-plate friction at 11 km with form factor and interference "
                     f"factor {Q_NEAR_WING}, base drag where the store has a base, Sears-Haack "
                     f"wave drag times {E_WAVE} from Mach 1.05, none below Mach {MACH_CRITICAL}; "
                     f"{what}")
            lines.append(f'{mach:g},{value:.5f},,estimated,"{basis}"')
        out[f"estimated/store_drag_{name}.csv"] = "\n".join(lines) + "\n"
    out["__tank__"] = f"{t_len:.3f} {t_dia:.3f} {t_wet:.2f}"
    return out


def main() -> int:
    if len(sys.argv) < 2:
        print(__doc__)
        return 2
    fm = Path(sys.argv[1])
    check = "--check" in sys.argv[2:]
    files = build(fm)
    t_len, t_dia, t_wet = files.pop("__tank__").split()
    tank = constants(fm / "stores" / "tank370.csv")
    bad = 0
    for key, want in (("length", t_len), ("diameter", t_dia), ("wetted_area", t_wet)):
        if abs(tank.get(key, -1.0) - float(want)) > 1e-9:
            print(f"FAIL: stores/tank370.csv {key} is {tank.get(key)}, the outline gives {want}")
            bad += 1
    for rel, text in files.items():
        path = fm / rel
        if check:
            if not path.exists() or path.read_text() != text:
                print(f"FAIL: {path} differs from a fresh run of store_drag.py")
                bad += 1
        else:
            path.write_text(text)
            print(f"wrote {path}")
    if bad == 0 and check:
        print(f"PASS: {len(files)} store drag tables match the tool")
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
