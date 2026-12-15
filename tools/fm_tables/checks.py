#!/usr/bin/env python3
"""Plausibility checks on transcribed alpha-beta tables.

A transcription error usually shows as a single value that breaks the
pattern of its neighbours, or as a broken left/right symmetry. Both checks
only point at cells to look at again; the scans hold real wind-tunnel
scatter, so a flagged value is kept when the page shows it.

* symmetry: longitudinal coefficients (CX, CZ, Cm) are even in beta, the
  lateral ones (CY, Cn, Cl) odd. Pairs (beta, -beta) whose mismatch is far
  above the table's typical mismatch are listed.
* smoothness: each value is compared with the mean of its neighbours along
  beta and along alpha; values whose residual is far above the table's
  median residual in both directions are listed.

    checks.py data/fm/tp1538/CX_dh0.csv ...
"""
from __future__ import annotations

import csv
import sys
from pathlib import Path

import numpy as np

ODD = ("CY", "CN", "CL")


def load(path: Path):
    rows = [r for r in csv.DictReader(ln for ln in path.open() if not ln.startswith("#"))]
    al = sorted({float(r["alpha_deg"]) for r in rows})
    be = sorted({float(r["beta_deg"]) for r in rows})
    v = np.full((len(al), len(be)), np.nan)
    for r in rows:
        v[al.index(float(r["alpha_deg"])), be.index(float(r["beta_deg"]))] = float(r["value"])
    return al, be, v


def robust(x: np.ndarray) -> float:
    x = x[np.isfinite(x)]
    return float(np.median(np.abs(x))) + 1e-6


def check(path: Path, k_sym: float = 8.0, k_smooth: float = 6.0) -> list[str]:
    al, be, v = load(path)
    name = path.stem
    out = []
    sign = -1.0 if name.startswith(ODD) else 1.0
    pairs = [(be.index(b), be.index(-b)) for b in be if b > 0 and -b in be]
    mis = np.array([[v[i, p] - sign * v[i, n] for p, n in pairs] for i in range(len(al))])
    s = robust(mis)
    for i in range(len(al)):
        bad = [j for j in range(len(pairs)) if abs(mis[i, j]) > k_sym * s]
        signs = {np.sign(mis[i, j]) for j in bad}
        if len(bad) >= 4 and len(signs) == 1:
            # the whole row leans one way: a real asymmetry of the model
            # (forebody vortices at high alpha), not a misread digit
            out.append(f"{name}: row asymmetry alpha={al[i]:g} ({len(bad)} pairs, "
                       f"mean {np.mean(mis[i, bad]):+.4f}) - systematic, not a cell error")
            continue
        for j in bad:
            p, n = pairs[j]
            out.append(f"{name}: symmetry alpha={al[i]:g} beta=+-{be[p]:g}: "
                       f"{v[i, p]:+.5f} vs {v[i, n]:+.5f}")
    # smoothness in beta (non-uniform spacing: linear interpolation of neighbours)
    def resid(axis_vals, arr):
        r = np.full(arr.shape, np.nan)
        x = np.array(axis_vals)
        for j in range(1, len(x) - 1):
            t = (x[j] - x[j - 1]) / (x[j + 1] - x[j - 1])
            r[:, j] = arr[:, j] - ((1 - t) * arr[:, j - 1] + t * arr[:, j + 1])
        return r
    rb = resid(be, v)
    ra = resid(al, v.T).T
    sb, sa = robust(rb), robust(ra)
    for i in range(len(al)):
        for j in range(len(be)):
            if (np.isfinite(rb[i, j]) and np.isfinite(ra[i, j])
                    and abs(rb[i, j]) > k_smooth * sb and abs(ra[i, j]) > k_smooth * sa):
                out.append(f"{name}: spike alpha={al[i]:g} beta={be[j]:g}: {v[i, j]:+.5f} "
                           f"(beta resid {rb[i, j]:+.4f}, alpha resid {ra[i, j]:+.4f})")
    return out


def main() -> int:
    n = 0
    for p in sys.argv[1:]:
        for line in check(Path(p)):
            print(line)
            n += 1
    print(f"{n} cells to look at")
    return 0


if __name__ == "__main__":
    sys.exit(main())
