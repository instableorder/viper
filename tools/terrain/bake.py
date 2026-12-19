#!/usr/bin/env python3
"""Bake a Viper theatre database from public elevation, land-cover and imagery data.

    python tools/terrain/bake.py tools/terrain/theatres/nevada.toml --out ~/.cache/viper/out/nevada

Downloads go to a cache (default ~/.cache/viper/terrain, or --cache) and are
reused, so only the first run needs the network; --offline refuses to
download. The output directory is replaced. Re-running with the same cache
gives byte-identical output (checked by --check-repeat in CI-style runs).

Stages: sources, geoid, sim and detail height tiles, render levels, imagery,
index and manifest. --skip-imagery bakes heights only.
"""
from __future__ import annotations

import argparse
import concurrent.futures as cf
import hashlib
import json
import multiprocessing as mp
import os
import shutil
import sys
import time
import tomllib
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))

from viper_terrain import TOOL_VERSION, airfields, heights, imagery, sources  # noqa: E402
from viper_terrain.geoid import from_geoid18  # noqa: E402
from viper_terrain.pack import images_to_bc7, pack_kind, write_checksums  # noqa: E402
from viper_terrain.tilefile import QUANTUM, encode, quantize  # noqa: E402,F401
from viper_terrain.tiling import BLOCKS, Rect, TileKey, cover, span_deg  # noqa: E402

# Source table rows. Tiles name their sources by these ids (DR-12 provenance).
SRC_DEM13, SRC_DEM1M, SRC_GEOID, SRC_WORLDCOVER, SRC_RUNWAYS, SRC_NAIP, SRC_S2, SRC_GLO90 = range(8)
SOURCE_INFO = {
    SRC_DEM13: ("USGS 3DEP 1/3 arc-second DEM", "https://www.usgs.gov/3d-elevation-program", "Public domain (U.S. Geological Survey)"),
    SRC_DEM1M: ("USGS 3DEP 1 m DEM", "https://www.usgs.gov/3d-elevation-program", "Public domain (U.S. Geological Survey)"),
    SRC_GEOID: ("NOAA NGS GEOID18 (PROJ-data us_noaa_g2018u0)", "https://geodesy.noaa.gov/GEOID/GEOID18/", "Public domain (NOAA)"),
    SRC_WORLDCOVER: ("ESA WorldCover 10 m 2021 v200", "https://esa-worldcover.org/", "CC BY 4.0, (c) ESA WorldCover project 2021 / Contains modified Copernicus Sentinel data (2021) processed by ESA WorldCover consortium"),
    SRC_RUNWAYS: ("FAA airport data (5010/NASR) runway thresholds", "https://www.faa.gov/airports/airport_safety/airportdata_5010", "Public domain (FAA)"),
    SRC_NAIP: ("USDA NAIP aerial imagery via Microsoft Planetary Computer", "https://naip-usdaonline.hub.arcgis.com/", "Public domain (USDA Farm Service Agency)"),
    SRC_S2: ("Copernicus Sentinel-2 L2A true colour (fill where NAIP has none), AWS Open Data", "https://registry.opendata.aws/sentinel-2-l2a-cogs/", "Free and open (Copernicus Sentinel data legal notice): Contains modified Copernicus Sentinel data [year]"),
}

_inputs: heights.Inputs | None = None


def _init_worker(cfg, paths):
    global _inputs
    _inputs = heights.Inputs(cfg, paths)


def _sim_tile(args):
    key, detail = args
    h = heights.base_heights(_inputs, key, detail)
    return key, h


def _encode(args):
    """Material lookup and tile encoding, in a worker (zlib and FNV are the slow part)."""
    from viper_terrain.tilefile import HeightTile
    key, q, bm, tmax, srcs = args
    return key, encode(HeightTile(key, q, bm, tmax, _inputs.material(key), srcs))


def _write_level(pool, out: Path, mos, blocks, keys, srcs, batch: int = 256) -> None:
    # Batches bound the memory: Pool.imap reads its whole input ahead, which
    # at level 13 over Nevada (16,000 tiles) held every tile's posts at once.
    keys = list(keys)
    for b in range(0, len(keys), batch):
        jobs = []
        for key in keys[b:b + batch]:
            t = heights.tile_from_mosaic(mos, blocks, key, None, srcs)
            jobs.append((key, t.q, t.blockmax, t.tilemax, srcs))
        for key, data in pool.imap(_encode, jobs, chunksize=4):
            write_bytes(out / "height" / key.rel_path("vht"), data)


def default_jobs() -> int:
    """One worker per core but one, and at most one per 3 GB of RAM: each
    worker holds its own copy of the source rasters (about 1.5 GB for Nevada)
    and the main process holds a whole level (4 GB at level 13)."""
    cores = max(1, (os.cpu_count() or 2) - 1)
    try:
        ram_gb = os.sysconf("SC_PAGE_SIZE") * os.sysconf("SC_PHYS_PAGES") / 2**30
    except (AttributeError, ValueError, OSError):
        return min(cores, 4)
    return max(1, min(cores, int(ram_gb // 3) - 1))


def log(msg: str) -> None:
    print(f"[{time.strftime('%H:%M:%S')}] {msg}", flush=True)


def load_config(path: Path) -> dict:
    with open(path, "rb") as f:
        return tomllib.load(f)


def runways_from(cfg: dict) -> list[airfields.Runway]:
    out = []
    for r in cfg.get("runway", []):
        (a_lat, a_lon, a_el), (b_lat, b_lon, b_el) = r["ends"]
        out.append(airfields.Runway(r["airport"], r["ident"],
                                    (airfields.dms(a_lat), airfields.dms(b_lat)),
                                    (airfields.dms(a_lon), airfields.dms(b_lon)),
                                    (float(a_el), float(b_el)), float(r["width_ft"])))
    return out


def fetch_sources(cfg: dict, cache: sources.Cache) -> tuple[dict, dict]:
    """Download (or find in cache) every raw input. Returns paths and records."""
    t = cfg["theatre"]
    box = (t["south"], t["north"], t["west"], t["east"])
    recs: dict[int, list[sources.FileRecord]] = {k: [] for k in SOURCE_INFO}
    paths: dict = {"dem13": [], "dem1m": {}, "worldcover": []}

    def get(url, rel, src):
        rec = cache.fetch(url, rel)
        recs[src].append(rec)
        return cache.path(rec)

    el = cfg["elevation"]
    log("sources: GEOID18")
    geoid_tif = get(el["geoid"], "geoid/" + el["geoid"].rsplit("/", 1)[1], SRC_GEOID)
    cells = sources.dem13_cells(*box)
    log(f"sources: 3DEP 1/3 arc-second, {len(cells)} cells")
    with cf.ThreadPoolExecutor(4) as ex:
        futs = [ex.submit(get, sources.dem13_url(lat, lon), f"3dep13/n{lat:02d}w{-lon:03d}.tif", SRC_DEM13)
                for lat, lon in cells]
        paths["dem13"] = [f.result() for f in futs]
    for d in el.get("detail", []):
        files = []
        for proj in d.get("dem1m", []):
            for tile, url in zip(proj["tiles"], sources.dem1m_urls(proj["project"], proj["tiles"])):
                log(f"sources: 3DEP 1 m {proj['project']} {tile}")
                files.append(get(url, f"3dep1m/{proj['project']}/{tile}.tif", SRC_DEM1M))
        paths["dem1m"][d["name"]] = files
    lc = cfg.get("landcover")
    if lc:
        urls = sources.worldcover_urls(lc["worldcover_version"], lc["worldcover_year"], *box)
        log(f"sources: ESA WorldCover, {len(urls)} tiles")
        paths["worldcover"] = [get(u, "worldcover/" + u.rsplit("/", 1)[1], SRC_WORLDCOVER) for u in urls]
    cache.save()
    paths["geoid_tif"] = geoid_tif
    return paths, recs


def write_bytes(path: Path, data: bytes) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_bytes(data)


def bake(cfg: dict, cfg_path: Path, out: Path, cache: sources.Cache, jobs: int, skip_imagery: bool,
         fmt: int = 2, codec: str = "bc7") -> None:
    t0 = time.time()
    t = cfg["theatre"]
    box = (t["south"], t["north"], t["west"], t["east"])
    el = cfg["elevation"]
    paths, recs = fetch_sources(cfg, cache)
    runways = runways_from(cfg)
    # Runway data comes from the config itself; record where it was published.
    cfg_sha = hashlib.sha256(cfg_path.read_bytes()).hexdigest()
    for ap in sorted({r.airport for r in runways}):
        recs[SRC_RUNWAYS].append(sources.FileRecord(f"https://airnav.com/airport/{ap}", f"{cfg_path.name}#runway",
                                                    0, cfg_sha, "FAA data effective 2026-11-26", ""))

    if out.exists():
        shutil.rmtree(out)
    out.mkdir(parents=True)

    log("geoid grid")
    geoid = from_geoid18(paths["geoid_tif"], *box)
    geoid.write(out / "geoid.vgd")
    paths["geoid_grid"] = geoid
    paths["runways"] = runways

    zs = el["sim_level"]
    base_rect = cover(zs, *box)
    details = []
    for d in el.get("detail", []):
        details.append((d, cover(d["level"], d["south"], d["north"], d["west"], d["east"])))
    render_levels = list(range(el["render_min_level"], zs))

    ctx = mp.get_context("spawn")
    with ctx.Pool(jobs, initializer=_init_worker, initargs=(cfg, paths)) as pool:
        # --- base sim level ---------------------------------------------------
        log(f"level {zs}: {base_rect.count} tiles")
        base = heights.LevelMosaic(base_rect)
        for key, h in pool.imap(_sim_tile, [(k, None) for k in base_rect.keys()], chunksize=4):
            base.put(key, quantize(h))
        base_src = [SRC_DEM13, SRC_GEOID] + ([SRC_RUNWAYS] if runways else [])

        # --- detail sim levels --------------------------------------------------
        detail_mosaics = []
        for d, rect in details:
            log(f"level {rect.z} detail '{d['name']}': {rect.count} tiles")
            mos = heights.LevelMosaic(rect)
            for key, h in pool.imap(_sim_tile, [(k, d["name"]) for k in rect.keys()], chunksize=4):
                from viper_terrain.tiling import post_lonlat
                lon, lat = post_lonlat(key)
                LON, LAT = np.meshgrid(lon, lat)
                hb = base.height_m(LON, LAT)
                mos.put(key, quantize(heights.feather(h, hb, key, rect, d["feather_posts"])))
            detail_mosaics.append((d, mos))

        # --- maxima, materials, write sim tiles ---------------------------------
        log("block maxima")
        bb = base.block_max()
        for _, mos in detail_mosaics:
            heights.fold_detail_into(bb, base_rect, mos)
        bb = heights.dilate(bb)
        have_lc = bool(paths["worldcover"])
        lc_src = [SRC_WORLDCOVER] if have_lc else []
        log(f"write level {zs}")
        _write_level(pool, out, base, bb, base_rect.keys(), sorted(base_src + lc_src))
        for d, mos in detail_mosaics:
            db = heights.dilate(mos.block_max())
            log(f"write level {mos.rect.z}")
            _write_level(pool, out, mos, db, mos.rect.keys(), sorted(base_src + [SRC_DEM1M] + lc_src))

        # --- render levels: sampled directly, same rules ------------------------
        render_rects = []
        for z in reversed(render_levels):
            rect = cover(z, *box)
            render_rects.append(rect)
            log(f"render level {z}: {rect.count} tiles")
            mos = heights.LevelMosaic(rect)
            for key, h in pool.imap(_sim_tile, [(k, None) for k in rect.keys()], chunksize=4):
                mos.put(key, quantize(h))
            db = heights.dilate(mos.block_max())
            _write_level(pool, out, mos, db, rect.keys(), sorted(base_src + lc_src))

    image_rects: list[Rect] = []
    image_recs: dict[int, list[dict]] = {}
    if not skip_imagery and cfg.get("imagery", {}).get("region"):
        image_rects, image_recs = bake_imagery(cfg, cache, out, jobs)

    # --- packs: one file per level (format 2) -----------------------------------
    bc7 = fmt >= 2 and codec == "bc7" and bool(image_rects)
    if bc7:
        n = images_to_bc7(out, jobs, log)
        log(f"imagery as BC7: {n} tiles")
    if fmt >= 2:
        pack_kind(out, "height", "vht")
        pack_kind(out, "image", "vbc" if bc7 else "jpg")
        log("packed tiles into one file per level")

    # --- index and manifest ------------------------------------------------------
    hmin = int(base.q.min())
    hmax = int(bb.max())
    lines = [
        f"viper-theatre {fmt}",
        f"name {t['name']}",
        f"bounds {t['south']!r} {t['north']!r} {t['west']!r} {t['east']!r}",
        f"sim_level {zs}",
        *(["image_codec bc7"] if bc7 else []),
        f"height_range {hmin / QUANTUM!r} {hmax / QUANTUM!r}",
        "geoid geoid.vgd",
        f"height {base_rect.z} {base_rect.x0} {base_rect.y0} {base_rect.x1} {base_rect.y1}",
    ]
    for _, rect in details:
        lines.append(f"height {rect.z} {rect.x0} {rect.y0} {rect.x1} {rect.y1}")
    for rect in reversed(render_rects):
        lines.append(f"height {rect.z} {rect.x0} {rect.y0} {rect.x1} {rect.y1}")
    for rect in image_rects:
        lines.append(f"image {rect.z} {rect.x0} {rect.y0} {rect.x1} {rect.y1}")
    for sid, (title, url, lic) in SOURCE_INFO.items():
        lines.append(f"source {sid} {title} | {url} | {lic}")
    (out / "theatre.vtx").write_text("\n".join(lines) + "\n", encoding="utf-8")

    manifest = {
        "format": f"viper-theatre {fmt}",
        "tool_version": TOOL_VERSION,
        "theatre": t,
        "config": cfg_path.name,
        "config_sha256": hashlib.sha256(cfg_path.read_bytes()).hexdigest(),
        "sources": [
            {"id": sid, "title": title, "url": url, "licence": lic,
             "files": [r.__dict__ for r in sorted(recs.get(sid, []), key=lambda r: r.path)]
             + image_recs.get(sid, [])}
            for sid, (title, url, lic) in SOURCE_INFO.items()
        ],
        "geoid": {"model": "GEOID18", "note": "h_ellipsoid = H_NAVD88 + N; NAD83(2011) treated as WGS-84"},
        "runways": [r.__dict__ for r in runways],
    }
    (out / "manifest.json").write_text(json.dumps(manifest, indent=1, sort_keys=True) + "\n", encoding="utf-8")
    if cfg.get("backdrop") is not None:
        from backdrop import add as add_backdrop  # tools/terrain/backdrop.py
        add_backdrop(cfg, out, cache, SRC_GLO90, log)
    write_checksums(out)
    log(f"done in {time.time() - t0:.0f} s -> {out}")


def _image_tile(args):
    key, ids = args
    items = [_img_items[i] for i in ids]
    rgb = imagery.bake_tile_rgb(key, items, _img_rasters)
    return key, None if rgb is None else imagery.encode_jpeg(rgb)


_img_items: dict = {}
_img_rasters: dict = {}


def _init_img(items, files):
    global _img_items, _img_rasters
    _img_items = {i.id: i for i in items}
    _img_rasters = {}
    for i in items:
        _img_rasters[i.id] = _LazyRaster(files[i.id], i.epsg)


class _LazyRaster:
    """Opens its file on first use; at most 64 stay open per worker."""
    _open: list["_LazyRaster"] = []

    def __init__(self, path, epsg):
        self.path, self.epsg, self.r = path, epsg, None

    def sample(self, lon, lat, edge=False):
        if self.r is None:
            if len(_LazyRaster._open) >= 64:
                old = _LazyRaster._open.pop(0)
                old.r.close()
                old.r = None
            self.r = imagery.ItemRaster(self.path, self.epsg)
            _LazyRaster._open.append(self)
        return self.r.sample(lon, lat, edge)


def bake_imagery(cfg: dict, cache: sources.Cache, out: Path, jobs: int):
    t = cfg["theatre"]
    im = cfg["imagery"]
    rects: list[Rect] = []
    recs: dict[int, list[dict]] = {}
    region_tiles: dict[TileKey, bool] = {}
    for reg in im["region"]:
        s = reg.get("south", t["south"]); n = reg.get("north", t["north"])
        w = reg.get("west", t["west"]); e = reg.get("east", t["east"])
        rect = cover(reg["level"], s, n, w, e)
        years = sorted({p.split(":")[1] for p in im["prefer"]})
        raw = imagery.item_list_cached(cache, [w, s, e, n], years)
        items = [it for it in imagery.pick_items(raw, im["prefer"]) if it.id not in set(im.get("exclude", []))]
        factor = {it.id: reg["overview"] for it in items}
        s2 = im.get("sentinel2")
        if s2 and reg.get("sentinel2_fill"):
            scenes = imagery.s2_scenes_cached(cache, s2["tiles"], s2["year"], s2["months"])
            fill = imagery.pick_s2(scenes, len(im["prefer"]), tuple(s2.get("colour", ())),
                                   1000.0 * s2.get("feather_km", 0.0))
            items += fill
            factor.update({it.id: s2.get("overview", 1) for it in fill})
        log(f"imagery '{reg['name']}': level {rect.z}, {rect.count} tiles, "
            f"{sum(it.state != 's2' for it in items)} NAIP items at 1/{reg['overview']}, "
            f"{sum(it.state == 's2' for it in items)} Sentinel-2 scenes")
        files = {}
        # Overview reads are small and latency-bound, so many run at once;
        # full-resolution copies are large, so only two (memory stays bounded).
        with cf.ThreadPoolExecutor(16) as small, cf.ThreadPoolExecutor(2) as large:
            futs = {(small if factor[it.id] >= 4 else large).submit(imagery.reduced_copy, cache, it, factor[it.id]): it
                    for it in items}
            for k, f in enumerate(cf.as_completed(futs)):
                files[futs[f].id] = f.result()
                if (k + 1) % 50 == 0:
                    log(f"  fetched {k + 1}/{len(items)}")
        if s2 and reg.get("sentinel2_fill") and s2.get("min_chroma"):
            # Washed-out NAIP quads (see imagery.mean_chroma) give way to
            # Sentinel-2 where a fill scene covers the whole quad.
            fill_boxes = [it.bbox for it in items if it.state == "s2"]
            cand = [it for it in items if it.state != "s2" and imagery.inside_any(it.bbox, fill_boxes)]
            with cf.ThreadPoolExecutor(jobs) as ex:  # each read decodes a whole copy; GDAL releases the GIL
                chroma = list(ex.map(lambda it: imagery.mean_chroma(files[it.id]), cand))
            grey = {it.id for it, c in zip(cand, chroma) if c < s2["min_chroma"]}
            items = [it for it in items if it.id not in grey]
            log(f"  {len(grey)} washed-out NAIP items replaced by Sentinel-2")
        for it in items:
            r = cache.records[imagery.item_rel(it, factor[it.id])]
            recs.setdefault(SRC_S2 if it.state == "s2" else SRC_NAIP, []).append(
                {"id": it.id, "datetime": it.datetime, "url": it.href, "overview": factor[it.id], "sha256": r.sha256})
        # Items per tile, in item (preference) order. Each item visits only
        # the tiles its bbox can touch (one tile of margin, then the exact
        # overlap test), instead of every tile testing every item.
        span = span_deg(rect.z)
        per_tile: dict[TileKey, list[str]] = {}
        for it in items:
            bw, bs, be, bn = it.bbox
            xa, xb = max(rect.x0, int((bw + 180.0) / span) - 1), min(rect.x1, int((be + 180.0) / span) + 1)
            ya, yb = max(rect.y0, int((90.0 - bn) / span) - 1), min(rect.y1, int((90.0 - bs) / span) + 1)
            for y in range(ya, yb + 1):
                for x in range(xa, xb + 1):
                    key = TileKey(rect.z, x, y)
                    if not (be < key.west or bw > key.east or bn < key.south or bs > key.north):
                        per_tile.setdefault(key, []).append(it.id)
        # Blocks of 16 x 16 tiles keep each worker on the same NAIP files.
        jobs_list = [(key, per_tile[key])
                     for key in sorted(per_tile, key=lambda k: (k.y // 16, k.x // 16, k.y, k.x))]
        ctx = mp.get_context("spawn")
        with ctx.Pool(jobs, initializer=_init_img, initargs=(items, files)) as pool:
            done = 0
            for key, jpg in pool.imap(_image_tile, jobs_list, chunksize=32):
                done += 1
                if jpg is not None:
                    write_bytes(out / "image" / key.rel_path("jpg"), jpg)
                    if reg is im["region"][0]:
                        region_tiles[key] = True
                if done % 5000 == 0:
                    log(f"  {done}/{len(jobs_list)} tiles")
        rects.append(rect)
    # Pyramid below the first (theatre-wide) region.
    first = im["region"][0]
    level = first["level"]
    # Each level is built from the JPEGs just written for the level below, four
    # children at a time, so memory stays small (the theatre region alone is
    # ~60k tiles, 12 GB as RGB).
    keys = sorted(region_tiles)
    while level > im.get("pyramid_min_level", level):
        parents: dict[TileKey, list[TileKey]] = {}
        for k in keys:
            parents.setdefault(k.parent(), []).append(k)
        nxt = []
        for pk in sorted(parents):
            ch = {(k.x & 1, k.y & 1): imagery.decode_jpeg((out / "image" / k.rel_path("jpg")).read_bytes())
                  for k in parents[pk]}
            rgb = imagery.downsample({(dx, dy): ch.get((dx, dy)) for dx in (0, 1) for dy in (0, 1)})
            if rgb is not None:
                write_bytes(out / "image" / pk.rel_path("jpg"), imagery.encode_jpeg(rgb))
                nxt.append(pk)
        level -= 1
        keys = nxt
        rect0 = Rect(level, min(k.x for k in keys), min(k.y for k in keys),
                     max(k.x for k in keys), max(k.y for k in keys))
        rects.append(rect0)
        log(f"imagery pyramid level {level}: {len(keys)} tiles")
    return rects, recs


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("config", type=Path)
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--cache", type=Path, default=Path(os.environ.get("VIPER_TERRAIN_CACHE", Path.home() / ".cache/viper/terrain")))
    ap.add_argument("--jobs", type=int, default=default_jobs(),
                    help="worker processes (default: one per core, at most one per 3 GB of RAM)")
    ap.add_argument("--offline", action="store_true", help="never download; fail if the cache lacks a file")
    ap.add_argument("--skip-imagery", action="store_true")
    ap.add_argument("--format", type=int, choices=(1, 2), default=2,
                    help="2 (default): one pack file per level; 1: loose tile files")
    ap.add_argument("--imagery", choices=("bc7", "jpeg"), default="bc7",
                    help="bc7 (default, format 2 only): GPU-ready compressed tiles; jpeg: smaller on disk")
    a = ap.parse_args()
    cfg = load_config(a.config)
    cache = sources.Cache(a.cache, a.offline)
    bake(cfg, a.config, a.out, cache, a.jobs, a.skip_imagery, a.format, a.imagery)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
