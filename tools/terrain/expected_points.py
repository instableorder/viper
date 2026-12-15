#!/usr/bin/env python3
"""Write reference heights for the C++ terrain tests from a baked theatre.

    python tools/terrain/expected_points.py data/terrain/nellis-test tests/terrain/nellis_expected.csv

Points are drawn with a fixed seed inside the theatre box, plus points on
tile edges and corners. The C++ service must reproduce each height to 1e-9 m
(same triangles, same posts), which checks the tile decoder and the
interpolation against the bake's own reader.
"""
from __future__ import annotations

import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from viper_terrain.reader import TheatreReader  # noqa: E402
from viper_terrain.tiling import span_deg  # noqa: E402


def main() -> int:
    root, out = Path(sys.argv[1]), Path(sys.argv[2])
    r = TheatreReader(root)
    vtx = {w[0]: w[1:] for w in (l.split() for l in (root / "theatre.vtx").read_text().splitlines()) if w}
    s, n, w, e = map(float, vtx["bounds"])
    rng = np.random.default_rng(20261215)
    pts = [(float(rng.uniform(s, n)), float(rng.uniform(w, e))) for _ in range(200)]
    for z in r.sim_levels:
        sp = span_deg(z)
        # Tile edges and corners inside the box at this level.
        xs = [sp * k - 180.0 for k in range(int(np.ceil((w + 180) / sp)), int(np.floor((e + 180) / sp)) + 1)]
        ys = [90.0 - sp * k for k in range(int(np.ceil((90 - n) / sp)), int(np.floor((90 - s) / sp)) + 1)]
        for x in xs[:6]:
            pts.append((float(rng.uniform(s, n)), x))
        for y in ys[:6]:
            pts.append((y, float(rng.uniform(w, e))))
        for x in xs[:3]:
            for y in ys[:3]:
                pts.append((y, x))
    lines = ["# lat_deg,lon_deg,ellipsoid_height_m,level,geoid_m (from tools/terrain/expected_points.py)"]
    for lat, lon in pts:
        h, z = r.ellipsoid_height(lat, lon)
        nn = float(r.geoid.undulation(np.array([lat]), np.array([lon]))[0])
        lines.append(f"{lat!r},{lon!r},{h!r},{z},{nn!r}")
    out.write_text("\n".join(lines) + "\n")
    print(f"{len(pts)} points -> {out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
