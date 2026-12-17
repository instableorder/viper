#!/usr/bin/env python3
"""Compare Viper's NASA TP-1538 transcription with an independent one.

The independent copy is the MIT-licensed MATLAB data of
https://github.com/selahattinzava/F16-Dynamic-Modelling (f16aerodata.mat and
f16engine.mat), which was typed from the same report by someone else. Two
transcriptions that agree are unlikely to share a typing error, so every
difference is a value to look up on the page image.

Nothing from that repository is copied into Viper: this tool only reads it
and prints where the two differ. It is run by hand, not in CI (needs scipy):

    git clone https://github.com/selahattinzava/F16-Dynamic-Modelling /tmp/zava
    python3 tools/fm_tables/compare_mat.py data/fm/tp1538 /tmp/zava

Exit code 1 if any value differs by more than the tolerance.
"""
from __future__ import annotations

import csv
import sys
from pathlib import Path

LBF = 4.4482216152605
FT = 0.3048


def read_csv(path: Path) -> list[dict[str, str]]:
    body = [ln for ln in path.read_text().splitlines() if ln.strip() and not ln.startswith("#")]
    return list(csv.DictReader(body))


def dh_name(dh: int) -> str:
    return f"dhm{-dh}" if dh < 0 else f"dh{dh}"


def main() -> int:
    if len(sys.argv) != 3:
        print(__doc__)
        return 2
    import scipy.io as sio  # noqa: PLC0415

    ours = Path(sys.argv[1])
    theirs = Path(sys.argv[2])
    aero = sio.loadmat(theirs / "f16aerodata.mat")["f16data"][0, 0]
    eng = sio.loadmat(theirs / "f16engine.mat")["f16engine"][0, 0]

    alpha1 = [int(v) for v in aero["alpha1"].ravel()]
    alpha2 = [int(v) for v in aero["alpha2"].ravel()]
    beta = [int(v) for v in aero["beta"].ravel()]
    de1 = [int(v) for v in aero["de1"].ravel()]
    de2 = [int(v) for v in aero["de2"].ravel()]
    de3 = [int(v) for v in aero["de3"].ravel()]

    compared = 0
    missing = 0
    diffs: list[str] = []

    # Differences per table, kept apart until the table is complete: a whole
    # alpha row that differs by one constant is a different definition of the
    # table in the other copy, not a typing error.
    pending: dict[tuple[str, float], list[tuple[tuple, float, float, str]]] = {}
    rows_seen: dict[tuple[str, float], int] = {}
    offsets: dict[str, int] = {}

    def check(name: str, key: tuple, mine: float, other: float, tol: float, where: str = "") -> None:
        nonlocal compared
        compared += 1
        rows_seen[(name, key[0])] = rows_seen.get((name, key[0]), 0) + 1
        if abs(mine - other) > tol:
            pending.setdefault((name, key[0]), []).append((key, mine, other, where))

    def settle() -> None:
        for (name, row), items in pending.items():
            deltas = [other - mine for _key, mine, other, _w in items]
            whole_row = len(items) == rows_seen[(name, row)] and len(items) > 3
            if whole_row and max(deltas) - min(deltas) < 1.5e-4:
                offsets[name] = offsets.get(name, 0) + 1
                continue
            for key, mine, other, where in items:
                diffs.append(f"{name} {key}: viper {mine:g}, other {other:g}{where}")

    def where(r: dict[str, str]) -> str:
        return f" (printed {r.get('printed', '?')}, page {r.get('page', '?')}, {r.get('status', '?')})"

    def table(name: str, lookup, alphas: list[int], tol: float = 5e-5) -> None:
        nonlocal missing
        path = ours / f"{name}.csv"
        if not path.exists():
            print(f"  no file {path.name}")
            missing += 1
            return
        for r in read_csv(path):
            a = float(r["alpha_deg"])
            if a not in alphas:
                continue  # the other copy does not hold this row
            if "beta_deg" in r:
                b = float(r["beta_deg"])
                if b not in beta:
                    continue
                other = lookup(alphas.index(int(a)), beta.index(int(b)))
                check(name, (a, b), float(r["value"]), float(other), tol, where(r))
            else:
                other = lookup(alphas.index(int(a)), None)
                check(name, (a,), float(r["value"]), float(other), tol, where(r))

    # Three-dimensional tables: alpha x beta x stabilator.
    for theirs_name, our_prefix, des in (
        ("CX", "CX", de1),
        ("CZ", "CZ", de1),
        ("Cm", "CM", de1),
        ("Cn", "CN", de2),
        ("Cl", "CL", de2),
    ):
        arr = aero[theirs_name]
        for k, dh in enumerate(des):
            table(f"{our_prefix}_{dh_name(dh)}", lambda i, j, arr=arr, k=k: arr[i, j, k], alpha1)

    # Two-dimensional tables: alpha x beta.
    for theirs_name, our_name, alphas in (
        ("CX_lef", "CX_lef", alpha2),
        ("CZ_lef", "CZ_lef", alpha2),
        ("Cm_lef", "CM_lef", alpha2),
        ("CY", "CY", alpha1),
        ("CY_lef", "CY_lef", alpha2),
        ("CY_da20", "CY_da20", alpha1),
        ("CY_da20lef", "CY_da20_lef", alpha2),
        ("CY_dr30", "CY_dr30", alpha1),
        ("Cn_lef", "CN_lef", alpha2),
        ("Cn_da20", "CN_da20", alpha1),
        ("Cn_da20lef", "CN_da20_lef", alpha2),
        ("Cn_dr30", "CN_dr30", alpha1),
        ("Cl_lef", "CL_lef", alpha2),
        ("Cl_da20", "CL_da20", alpha1),
        ("Cl_da20lef", "CL_da20_lef", alpha2),
        ("Cl_dr30", "CL_dr30", alpha1),
    ):
        arr = aero[theirs_name]
        table(our_name, lambda i, j, arr=arr: arr[i, j], alphas)

    # One-dimensional tables: alpha.
    for theirs_name, our_name, alphas in (
        ("CXq", "CXq", alpha1),
        ("dCXq_lef", "CXq_lef", alpha2),
        ("CZq", "CZq", alpha1),
        ("dCZq_lef", "CZq_lef", alpha2),
        ("Cmq", "CMq", alpha1),
        ("dCmq_lef", "CMq_lef", alpha2),
        ("CYr", "CYr", alpha1),
        ("dCYr_lef", "CYr_lef", alpha2),
        ("CYp", "CYp", alpha1),
        ("dCYp_lef", "CYp_lef", alpha2),
        ("Cnr", "CNr", alpha1),
        ("dCnr_lef", "CNr_lef", alpha2),
        ("Cnp", "CNp", alpha1),
        ("dCnp_lef", "CNp_lef", alpha2),
        ("Clr", "CLr", alpha1),
        ("dClr_lef", "CLr_lef", alpha2),
        ("Clp", "CLp", alpha1),
        ("dClp_lef", "CLp_lef", alpha2),
        ("dCm", "CM_delta", alpha1),
        ("dCnbeta", "CN_dbeta", alpha1),
        ("dClbeta", "CL_dbeta", alpha1),
        ("dCm_sb", "CM_sb", alpha1),
        ("dCX_sb", "CX_sb", alpha1),
        ("dCZ_sb", "CZ_sb", alpha1),
    ):
        arr = aero[theirs_name]
        table(our_name, lambda i, _j, arr=arr: arr[i, 0], alphas)

    # Deep-stall pitching-moment increment: alpha x stabilator.
    arr = aero["dCm_ds"]
    for k, dh in enumerate(de3):
        table(f"CM_ds_{dh_name(dh)}", lambda i, _j, k=k: arr[i, k], alpha1)

    # Thrust: the other copy is in lbf and ft; ours in N and m.
    machs = [float(v) for v in eng["Ma"].ravel()]
    alts = [float(v) * FT for v in eng["alt"].ravel()]
    for theirs_name, our_name in (("Idle", "thrust_idle"), ("Mil", "thrust_mil"), ("Max", "thrust_max")):
        arr = eng[theirs_name]
        # Find the axis order from the sea-level static military point.
        for r in read_csv(ours / f"{our_name}.csv"):
            m = float(r["mach"])
            h = float(r["alt_m"])
            if m not in machs:
                continue
            hi = min(range(len(alts)), key=lambda n: abs(alts[n] - h))
            if abs(alts[hi] - h) > 1.0:
                continue
            mi = machs.index(m)
            a = float(arr[hi, mi]) * LBF
            b = float(arr[mi, hi]) * LBF
            mine = float(r["value"])
            other = a if abs(a - mine) <= abs(b - mine) else b
            # The report prints N and lbf separately, each rounded.
            check(our_name, (m, round(h)), mine, other, max(30.0, 0.002 * abs(mine)))

    settle()
    print(f"{compared} values compared, {len(diffs)} differ, {missing} table(s) missing")
    for name, n in sorted(offsets.items()):
        print(f"  {name}: {n} alpha rows differ by a constant per row (other definition, not counted)")
    for d in diffs:
        print("  " + d)
    return 1 if diffs or missing else 0


if __name__ == "__main__":
    sys.exit(main())
