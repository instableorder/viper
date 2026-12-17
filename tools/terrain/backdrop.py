#!/usr/bin/env python3
"""Add (or redo) the backdrop of a baked theatre: the ground beyond its box
out to about 600 km, from Copernicus DEM GLO-90 (viper_terrain/backdrop.py).

    python tools/terrain/backdrop.py tools/terrain/theatres/nevada.toml ~/.cache/viper/out/nevada2

The bake does the same at its end when the config has a [backdrop] table;
this tool adds it to a theatre baked before, without a rebake. It writes
backdrop.vbd, the "backdrop" and source lines of theatre.vtx, the source in
manifest.json and the three files' lines in SHA256SUMS.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import sys
import time
import tomllib
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from viper_terrain import backdrop, sources  # noqa: E402
from viper_terrain.geoid import from_geoid18  # noqa: E402

DEFAULTS = {"reach_km": 600.0, "step_arcsec": 30}


def settings(cfg: dict) -> dict:
    return {**DEFAULTS, **cfg.get("backdrop", {})}


def add(cfg: dict, out: Path, cache: sources.Cache, source_id: int, log=print) -> None:
    """Fetch, grid and write the backdrop into a baked theatre at out."""
    t0 = time.time()
    b = settings(cfg)
    s, n, w, e = backdrop.box(cfg["theatre"], float(b["reach_km"]))
    log(f"backdrop: {s}..{n} N, {w}..{e} E, {(n - s) * (e - w)} GLO-90 cells")
    files, recs = backdrop.fetch(cache, s, n, w, e)
    el = cfg["elevation"]
    rec = cache.fetch(el["geoid"], "geoid/" + el["geoid"].rsplit("/", 1)[1])
    geoid = from_geoid18(cache.path(rec), s, n, w, e)
    h, step = backdrop.grid(files, geoid, s, n, w, e, int(b["step_arcsec"]))
    backdrop.write(out / "backdrop.vbd", h, float(n), float(w), step)
    log(f"backdrop: {h.shape[1]} x {h.shape[0]} posts, {len(files)} land cells, "
        f"{h.min():.0f}..{h.max():.0f} m, {(out / 'backdrop.vbd').stat().st_size / 1e6:.1f} MB "
        f"in {time.time() - t0:.0f} s")

    # Index: one backdrop line, one source line (replacing earlier ones).
    vtx = out / "theatre.vtx"
    lines = [ln for ln in vtx.read_text(encoding="utf-8").splitlines()
             if not ln.startswith("backdrop ") and not ln.startswith(f"source {source_id} ")]
    lines.append("backdrop backdrop.vbd")
    lines.append(f"source {source_id} {backdrop.TITLE} | {backdrop.URL} | {backdrop.LICENCE}")
    vtx.write_text("\n".join(lines) + "\n", encoding="utf-8")

    man_path = out / "manifest.json"
    if man_path.exists():
        man = json.loads(man_path.read_text(encoding="utf-8"))
        srcs = [x for x in man.get("sources", []) if x.get("id") != source_id]
        srcs.append({"id": source_id, "title": backdrop.TITLE, "url": backdrop.URL,
                     "licence": backdrop.LICENCE,
                     "files": [r.__dict__ for r in sorted(recs, key=lambda r: r.path)]})
        man["sources"] = srcs
        man["backdrop"] = {"reach_km": b["reach_km"], "step_arcsec": b["step_arcsec"],
                           "box": [s, n, w, e], "heights": "GLO-90 (EGM2008) + GEOID18 undulation"}
        man_path.write_text(json.dumps(man, indent=1, sort_keys=True) + "\n", encoding="utf-8")

    sums = out / "SHA256SUMS"
    if sums.exists():
        changed = ["theatre.vtx", "manifest.json", "backdrop.vbd"]
        keep = [ln for ln in sums.read_text(encoding="utf-8").splitlines()
                if ln and ln.split("  ", 1)[1] not in changed]
        for name in changed:
            if (out / name).exists():
                keep.append(f"{hashlib.sha256((out / name).read_bytes()).hexdigest()}  {name}")
        keep.sort(key=lambda ln: ln.split("  ", 1)[1])
        sums.write_text("\n".join(keep) + "\n", encoding="utf-8")


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("config", type=Path)
    ap.add_argument("theatre", type=Path, help="baked theatre directory")
    ap.add_argument("--cache", type=Path, default=Path.home() / ".cache" / "viper" / "terrain")
    ap.add_argument("--offline", action="store_true")
    a = ap.parse_args(argv)
    with a.config.open("rb") as f:
        cfg = tomllib.load(f)
    if not (a.theatre / "theatre.vtx").exists():
        raise SystemExit(f"{a.theatre}: no theatre.vtx")
    import bake  # the source ids live there
    add(cfg, a.theatre, sources.Cache(a.cache, a.offline), bake.SRC_GLO90)
    return 0


if __name__ == "__main__":
    sys.exit(main())
