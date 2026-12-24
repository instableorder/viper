#!/usr/bin/env python3
"""Make a stress scene file from a dated OpenStreetMap XML extract.

    python3 tools/stress/extract_osm.py tools/stress/scenes/vegas.toml \\
        --osm ~/.cache/viper/osm/vegas-2026-12-23.osm.gz --theatre ~/.cache/viper/out/nevada

What it does (the pattern of tools/terrain/bake.py: local, memory-capped, byte
for byte the same on every run with the same inputs):

  1. checks the extract against the SHA-256 recorded in the scene definition
     (a different file is a different benchmark; a missing checksum is refused);
  2. streams the OSM XML (xml.etree.ElementTree.iterparse, stdlib only) for the
     buildings, the road and waterway ribbons and the keep-out shapes;
  3. scatters trees: density per the theatre's surface classes (Trees, Shrub,
     Built, ...), minus roads, water, runways and building pads from the OSM
     geometry, seeded (the same seed gives the same trees), at most max_trees;
  4. writes one scene file (scenefile.py documents the format; the renderer's
     `viper --stress ID` loads it, taking the ground height from the theatre).

No third-party packages and no network: the extract is a file you downloaded
yourself (BBBike's "custom area" gives OSM XML; Geofabrik's pbf is not read).
The scene file is derived from OpenStreetMap data (ODbL, DR-14): it stays on
this machine, in ~/.cache/viper/stress, and this tool refuses to write it inside
the repository so it cannot be committed by accident. Wherever a picture of it is
published (a pull request included, the repository is public, DR-21) put the
line "(c) OpenStreetMap contributors" with it.
"""
from __future__ import annotations

import argparse
import hashlib
import os
import sys
import tomllib
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

import classes  # noqa: E402
import osm  # noqa: E402
import scatter  # noqa: E402
import scenefile  # noqa: E402
from geo import Projection  # noqa: E402

REPO_ROOT = Path(__file__).resolve().parents[2]
FILE_ID = "VIPER-STRESS"


def cache_dir() -> Path:
    base = os.environ.get("XDG_CACHE_HOME")
    return (Path(base) if base else Path.home() / ".cache") / "viper"


def sha256_of(path: Path) -> str:
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for block in iter(lambda: f.read(1 << 20), b""):
            h.update(block)
    return h.hexdigest()


def check_out_path(out: Path) -> None:
    resolved = out.resolve()
    if resolved == REPO_ROOT or REPO_ROOT in resolved.parents:
        raise SystemExit(f"refusing to write {out}: it is inside the repository. A scene made from "
                         "OpenStreetMap data (ODbL) stays local, never committed. Use ~/.cache/viper/stress.")


def limit_memory(gigabytes: float) -> None:
    try:
        import resource
    except ImportError:  # Windows: no rlimit
        return
    cap = int(gigabytes * (1 << 30))
    soft, hard = resource.getrlimit(resource.RLIMIT_AS)
    resource.setrlimit(resource.RLIMIT_AS, (cap if hard == resource.RLIM_INFINITY else min(cap, hard), hard))


def build_scene(definition: dict, stream, class_at_latlon, proj: Projection, *, seed: int | None = None,
                max_trees: int | None = None) -> tuple[scenefile.Scene, osm.Features]:
    """The scene of a definition from an OSM XML stream and a surface-class lookup
    (lat, lon -> class). Everything but the file I/O: the unit tests drive it."""
    sc = definition["scene"]
    sp = definition["scatter"]
    seed = sp["seed"] if seed is None else seed
    max_trees = sp["max_trees"] if max_trees is None else max_trees
    cell = float(sp["cell_m"])
    e0, n0 = proj.to_local(sc["south"], sc["west"])
    e1, n1 = proj.to_local(sc["north"], sc["east"])
    box = (e0, n0, e1, n1)

    feats = osm.parse_osm(stream, proj, box, default_height=float(sp["default_building_height_m"]))

    keepout = scatter.Exclusions()
    for pts, half_width in feats.keepout_lines:
        keepout.add_line(pts, half_width)
    for ring, margin in feats.keepout_polygons:
        keepout.add_polygon(ring, margin)

    def class_at(east: float, north: float) -> int:
        return class_at_latlon(*proj.to_geodetic(east, north))

    grid, nx, ny = scatter.class_grid(box, cell, class_at)
    trees = scatter.scatter(box, cell, grid, nx, ny, keepout, seed, max_trees)

    scene = scenefile.Scene(scenefile.Anchor(proj.lat0, proj.lon0, float(sc["anchor_height_m"]),
                                             proj.m_per_deg_lat, proj.m_per_deg_lon), seed)
    scene.buildings = [scenefile.Building(b.east, b.north, b.height, b.ring) for b in feats.buildings]
    scene.ribbons = ([scenefile.Ribbon(scenefile.ROAD, r.width, r.points) for r in feats.roads] +
                     [scenefile.Ribbon(scenefile.WATERWAY, r.width, r.points) for r in feats.waterways])
    scene.trees = trees
    return scene, feats


def main(argv: list[str]) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("scene", type=Path, help="scene definition (tools/stress/scenes/*.toml)")
    ap.add_argument("--osm", type=Path, help="the OSM XML extract (.osm, .osm.gz, .osm.bz2, .osm.xz); "
                    "default: the file named in the definition, under <cache dir>/osm")
    ap.add_argument("--theatre", type=Path, help="a baked theatre with the box (its surface classes); not needed "
                    "for --print-sha256")
    ap.add_argument("--out", type=Path, help="default: <cache dir>/stress/<id>.vscene")
    ap.add_argument("--seed", type=int, help="override the definition's scatter seed")
    ap.add_argument("--max-trees", type=int, help="override the definition's tree cap")
    ap.add_argument("--print-sha256", action="store_true",
                    help="print the extract's SHA-256 (to record it in the definition) and stop")
    ap.add_argument("--memory-limit-gb", type=float, default=8.0, help="address space cap, Linux (default 8)")
    args = ap.parse_args(argv)

    definition = tomllib.loads(args.scene.read_text(encoding="utf-8"))
    sc = definition["scene"]
    src = definition["osm"]
    path = args.osm or (cache_dir() / "osm" / src["file"] if src["file"] else None)
    if path is None or not path.is_file():
        print("no OSM extract: download one (BBBike 'OSM XML gzip' for the box in the definition), "
              "put it under ~/.cache/viper/osm and name it with --osm or in the definition", file=sys.stderr)
        return 2
    digest = sha256_of(path)
    if args.print_sha256:
        print(f"{digest}  {path.name}")
        return 0
    if not src["sha256"]:
        print(f"the definition records no checksum for the extract: record `sha256 = \"{digest}\"` "
              f"(and its date) in {args.scene} after looking at the file, and commit it", file=sys.stderr)
        return 2
    if digest != src["sha256"].lower():
        print(f"{path} has SHA-256 {digest}, the definition records {src['sha256']}: a different "
              "extract is a different benchmark", file=sys.stderr)
        return 2
    if args.theatre is None:
        print("--theatre DIR is needed: the density of the trees follows its surface classes", file=sys.stderr)
        return 2
    out = args.out or (cache_dir() / "stress" / f"{sc['id']}.vscene")
    check_out_path(out)
    limit_memory(args.memory_limit_gb)

    proj = Projection.at(float(sc["anchor_lat"]), float(sc["anchor_lon"]))
    theatre = classes.TheatreClasses(args.theatre)
    with osm.open_osm(path) as stream:
        scene, feats = build_scene(definition, stream, theatre.class_at, proj, seed=args.seed,
                                   max_trees=args.max_trees)
    data = scenefile.write_scene(scene)
    out.parent.mkdir(parents=True, exist_ok=True)
    tmp = out.with_suffix(".tmp")
    tmp.write_bytes(data)
    tmp.replace(out)
    print(f"{FILE_ID} {sc['id']}: {len(scene.buildings)} buildings ({sum(1 for b in feats.buildings if not b.height_known)} "
          f"with the default height), {len(scene.ribbons)} ribbons, {len(scene.trees)} trees, seed {scene.seed}")
    print(f"  {feats.nodes_kept} of {feats.nodes_seen} nodes in the box, {feats.ways_seen} ways, "
          f"{feats.relations_ignored} relations not read, {feats.buildings_skipped} footprints unusable")
    print(f"  extract {path.name} sha256 {digest}")
    print(f"  wrote {out} ({len(data) / 1e6:.1f} MB), FNV-1a 64 {int.from_bytes(data[-8:], 'little'):016x}")
    print("  derived from OpenStreetMap (c) OpenStreetMap contributors, ODbL: keep it local")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
