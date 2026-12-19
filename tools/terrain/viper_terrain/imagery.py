"""NAIP aerial imagery to 256x256 JPEG tiles on the theatre quadtree.

NAIP (USDA Farm Service Agency, public domain) is read from the cloud-
optimised GeoTIFFs that Microsoft's Planetary Computer hosts. Only the
overview level a region needs is fetched (for example 1/8 resolution, 4.8 m,
for the whole theatre), and that reduced copy is what the cache keeps, so a
re-bake never downloads again.

Mosaic rule: items are ranked by the configured state/year preference, then
by id; for each pixel the first item with a non-black sample wins. Pixels are
sampled bilinearly in the item's UTM grid at the pixel centre. Imagery is RGB
only (the NIR band is dropped); NAIP quads are not colour balanced yet.
Sentinel-2 fills the gaps NAIP leaves (see the end of this file).
"""
from __future__ import annotations

import io
import json
import sys
import time
from dataclasses import dataclass
from pathlib import Path

import numpy as np

from . import sources
from .tiling import TileKey, cell_centre_lonlat

PX = 256
JPEG_QUALITY = 88


@dataclass
class Item:
    id: str
    href: str
    datetime: str
    year: str
    state: str
    epsg: int
    bbox: list[float]
    rank: int
    # Per-band linear colour map (r_gain, r_off, g_gain, g_off, b_gain, b_off)
    # applied when sampling; empty = as stored. Used to bring Sentinel-2
    # true colour close to NAIP.
    colour: tuple = ()
    # Sentinel-2 only: width (m) of the ramp from the scene's raster edge
    # over which its weight rises from 0 to 1 when overlapping scenes are
    # blended (imagery.sentinel2.feather_km); 0 = first scene wins, hard edge.
    feather_m: float = 0.0


def pick_items(raw: list[dict], prefer: list[str]) -> list[Item]:
    """prefer: ['nv:2024', 'nv:2022', 'ca:2024', ...] earlier wins."""
    order = {p: i for i, p in enumerate(prefer)}
    out = []
    for r in raw:
        key = f"{r['state']}:{r['year']}"
        if key in order:
            out.append(Item(r["id"], r["href"], r["datetime"], r["year"], r["state"], int(r["epsg"]),
                            r["bbox"], order[key]))
    out.sort(key=lambda i: (i.rank, i.id))
    # The same quarter quadrangle (id like "nv_m_3611556_ne_11_060_2024...")
    # appears once per year; keep only the preferred one. Neighbouring
    # states' quads overlap only at borders, where both are kept.
    best: dict[str, Item] = {}
    for it in out:
        parts = it.id.split("_")
        quad = "_".join(parts[:4]) if len(parts) >= 4 else it.id
        best.setdefault(quad, it)
    return sorted(best.values(), key=lambda i: (i.rank, i.id))


def item_rel(item: Item, factor: int) -> str:
    """Cache path of an item's reduced copy."""
    if item.state == "s2":
        return f"s2/{item.id[4:9]}/{item.id}_r{factor}.tif"
    return f"naip/{item.state}/{item.year}/{item.id}_r{factor}.tif"


def reduced_copy(cache: sources.Cache, item: Item, factor: int) -> Path:
    """Cached RGB copy of an item at 1/factor resolution (an overview level)."""
    rel = item_rel(item, factor)
    rec = cache.records.get(rel)
    dest = cache.root / rel
    if rec and dest.exists():
        return dest
    if cache.offline:
        raise FileNotFoundError(f"{rel} not in cache and --offline given")
    dest.parent.mkdir(parents=True, exist_ok=True)
    tmp = dest.with_suffix(".part.tif")
    # GDAL retries HTTP errors itself but not a truncated body ("got 0 bytes"),
    # so the whole copy is retried with backoff (and a fresh NAIP token).
    for attempt in range(5):
        try:
            _copy_reduced(item, factor, tmp, renew_token=attempt > 0)
            break
        except Exception as e:  # rasterio raises RasterioIOError / CPLE_* types
            tmp.unlink(missing_ok=True)
            if attempt == 4:
                raise
            print(f"  retry {item.id}: {e}", file=sys.stderr)
            time.sleep(2 ** (attempt + 1))
    tmp.replace(dest)
    cache.put(rel, item.href, dest)
    return dest


def _copy_reduced(item: Item, factor: int, tmp: Path, renew_token: bool = False) -> None:
    import rasterio
    from rasterio.windows import Window
    url = "/vsicurl/" + item.href
    if item.state != "s2":
        url += "?" + sources.naip_token(renew=renew_token)
    env = {"GDAL_DISABLE_READDIR_ON_OPEN": "EMPTY_DIR", "GDAL_HTTP_MAX_RETRY": "5", "GDAL_HTTP_RETRY_DELAY": "2",
           "GDAL_CACHEMAX": 256, "GDAL_HTTP_MERGE_CONSECUTIVE_RANGES": "YES", "GDAL_HTTP_MULTIPLEX": "YES",
           "GDAL_HTTP_VERSION": "2", "CPL_VSIL_CURL_CHUNK_SIZE": "1048576"}
    with rasterio.Env(**env), rasterio.open(url) as ds:
        h, w = ds.height // factor, ds.width // factor
        t = ds.transform * ds.transform.scale(ds.width / w, ds.height / h)
        prof = dict(driver="GTiff", width=w, height=h, count=3, dtype="uint8", crs=ds.crs, transform=t,
                    compress="deflate", tiled=True, blockxsize=256, blockysize=256)
        # Copy in strips of 1024 output rows so a full-resolution item never
        # sits in memory whole (GDAL picks the matching overview).
        with rasterio.open(tmp, "w", **prof) as out:
            for r0 in range(0, h, 1024):
                rows = min(1024, h - r0)
                src = Window(0, r0 * ds.height / h, ds.width, rows * ds.height / h)
                a = ds.read([1, 2, 3], window=src, out_shape=(3, rows, w))
                out.write(a, window=Window(0, r0, w, rows))


class ItemRaster:
    """A cached NAIP copy, read window by window (memory stays small)."""

    def __init__(self, path: Path, epsg: int):
        import rasterio
        from pyproj import Transformer
        self.ds = rasterio.open(path)
        t = self.ds.transform
        self.x0, self.dx, self.y0, self.dy = t.c, t.a, t.f, t.e
        self.tf = Transformer.from_crs("EPSG:4269", f"EPSG:{epsg}", always_xy=True)

    def close(self) -> None:
        self.ds.close()

    def sample(self, lon: np.ndarray, lat: np.ndarray, edge: bool = False):
        """RGB (bilinear) and validity at the points; with edge=True also the
        distance (m) from each point to the nearest edge of the raster."""
        from rasterio.windows import Window
        x, y = self.tf.transform(lon, lat)
        col = (np.asarray(x) - self.x0) / self.dx - 0.5
        row = (np.asarray(y) - self.y0) / self.dy - 0.5
        h, w = self.ds.height, self.ds.width
        ok = (col >= 0) & (row >= 0) & (col < w - 1) & (row < h - 1)
        out = np.zeros(lon.shape + (3,), np.float64)
        dist = None
        if edge:
            d = np.minimum(np.minimum(col, (w - 1) - col), np.minimum(row, (h - 1) - row))
            dist = np.maximum(d, 0.0) * abs(self.dx)
        if not ok.any():
            return (out, ok, dist) if edge else (out, ok)
        c, r = col[ok], row[ok]
        c0, r0 = int(np.floor(c.min())), int(np.floor(r.min()))
        c1, r1 = int(np.floor(c.max())) + 2, int(np.floor(r.max())) + 2
        a = self.ds.read([1, 2, 3], window=Window(c0, r0, c1 - c0, r1 - r0))
        i, j = np.floor(r).astype(np.int64) - r0, np.floor(c).astype(np.int64) - c0
        fr, fc = (r - np.floor(r))[:, None], (c - np.floor(c))[:, None]
        p00 = a[:, i, j].T.astype(np.float64)
        p01 = a[:, i, j + 1].T.astype(np.float64)
        p10 = a[:, i + 1, j].T.astype(np.float64)
        p11 = a[:, i + 1, j + 1].T.astype(np.float64)
        top = p00 + fc * (p01 - p00)
        bot = p10 + fc * (p11 - p10)
        out[ok] = top + fr * (bot - top)
        # Black collar pixels are nodata in NAIP files.
        black = (p00.sum(1) == 0) | (p01.sum(1) == 0) | (p10.sum(1) == 0) | (p11.sum(1) == 0)
        ok_idx = np.flatnonzero(ok)
        ok[ok_idx[black]] = False
        return (out, ok, dist) if edge else (out, ok)


def bake_tile_rgb(key: TileKey, items: list[Item], rasters: dict[str, ItemRaster]) -> np.ndarray | None:
    lon, lat = cell_centre_lonlat(key, PX)
    LON, LAT = np.meshgrid(lon, lat)
    rgb = np.zeros((PX, PX, 3), np.float64)
    have = np.zeros((PX, PX), bool)
    # Feathered Sentinel-2 scenes are blended where they overlap, each
    # weighted by its distance from its own raster edge, so the change from
    # one scene (date, sun, haze) to the next is spread over the overlap
    # instead of a straight seam. They come after NAIP in rank order, so
    # NAIP still wins wherever it has data.
    acc = wsum = None
    for it in items:
        if have.all():
            break
        w, s, e, n = it.bbox
        if e < key.west or w > key.east or n < key.south or s > key.north:
            continue
        todo = ~have
        if it.feather_m > 0.0:
            vals, ok, dist = rasters[it.id].sample(LON[todo], LAT[todo], edge=True)
        else:
            vals, ok = rasters[it.id].sample(LON[todo], LAT[todo])
        if it.colour:
            g = np.array(it.colour[0::2], np.float64)
            o = np.array(it.colour[1::2], np.float64)
            vals = vals * g + o
        idx = np.flatnonzero(todo.ravel())[ok]
        if it.feather_m > 0.0:
            if acc is None:
                acc = np.zeros((PX * PX, 3), np.float64)
                wsum = np.zeros(PX * PX, np.float64)
            # A small floor keeps a lone scene's own edge (no neighbour to
            # blend with) at full value.
            wt = np.clip(dist[ok] / it.feather_m, 1e-3, 1.0)
            acc[idx] += vals[ok] * wt[:, None]
            wsum[idx] += wt
            continue
        rgb.reshape(-1, 3)[idx] = vals[ok]
        have.ravel()[idx] = True
    if acc is not None:
        got = (wsum > 0.0) & ~have.ravel()
        rgb.reshape(-1, 3)[got] = acc[got] / wsum[got, None]
        have.ravel()[got] = True
    if not have.any():
        return None
    return np.clip(np.floor(rgb + 0.5), 0, 255).astype(np.uint8)


def encode_jpeg(rgb: np.ndarray) -> bytes:
    from PIL import Image
    buf = io.BytesIO()
    Image.fromarray(rgb, "RGB").save(buf, "JPEG", quality=JPEG_QUALITY, optimize=False, progressive=False)
    return buf.getvalue()


def decode_jpeg(data: bytes) -> np.ndarray:
    from PIL import Image
    return np.asarray(Image.open(io.BytesIO(data)).convert("RGB"))


def downsample(children: dict[tuple[int, int], np.ndarray | None]) -> np.ndarray | None:
    """Parent tile from its four children ((dx, dy) -> rgb), 2x2 box filter."""
    if all(v is None for v in children.values()):
        return None
    big = np.zeros((2 * PX, 2 * PX, 3), np.float64)
    wsum = np.zeros((2 * PX, 2 * PX, 1), np.float64)
    for (dx, dy), v in children.items():
        if v is not None:
            big[dy * PX:(dy + 1) * PX, dx * PX:(dx + 1) * PX] = v
            wsum[dy * PX:(dy + 1) * PX, dx * PX:(dx + 1) * PX] = 1.0
    s = big.reshape(PX, 2, PX, 2, 3).sum(axis=(1, 3))
    n = wsum.reshape(PX, 2, PX, 2, 1).sum(axis=(1, 3))
    return np.clip(np.floor(s / np.maximum(n, 1) + 0.5), 0, 255).astype(np.uint8)


def item_list_cached(cache: sources.Cache, bbox: list[float], years: list[str]) -> list[dict]:
    """The STAC search result is cached too, so a re-bake uses the same items."""
    rel = f"naip/items_{'_'.join(f'{v:g}' for v in bbox)}_{'_'.join(sorted(years))}.json"
    p = cache.root / rel
    if p.exists():
        return json.loads(p.read_text())
    if cache.offline:
        raise FileNotFoundError(f"{rel} not in cache and --offline given")
    raw = sources.naip_items(bbox, years)
    p.parent.mkdir(parents=True, exist_ok=True)
    p.write_text(json.dumps(raw, indent=1))
    cache.put(rel, sources.PC_STAC, p)
    return raw


# --- Sentinel-2 fill where NAIP has no imagery -------------------------------
#
# NAIP is not flown over some restricted areas (in Nevada the test and
# training range). There the theatre region falls back to Sentinel-2 L2A
# true colour (10 m, Copernicus data, free and open). Per MGRS tile the
# clearest complete scene of the configured months wins (nodata <= 0.5 %,
# then lowest cloud cover, then id); if no complete scene exists the next
# clearest one is added to fill the swath edge.


def s2_scenes_cached(cache: sources.Cache, tiles: list[str], year: int, months: list[int]) -> list[dict]:
    rel = f"s2/scenes_{'_'.join(sorted(tiles))}_{year}_{'_'.join(str(m) for m in months)}.json"
    p = cache.root / rel
    if p.exists():
        return json.loads(p.read_text())
    if cache.offline:
        raise FileNotFoundError(f"{rel} not in cache and --offline given")
    raw = [sc for t in sorted(tiles) for sc in sources.s2_scenes(t, year, months)]
    p.parent.mkdir(parents=True, exist_ok=True)
    p.write_text(json.dumps(raw, indent=1))
    cache.put(rel, sources.S2_COGS, p)
    return raw


def pick_s2(scenes: list[dict], rank: int, colour: tuple, feather_m: float = 0.0) -> list[Item]:
    out = []
    for tile in sorted({sc["tile"] for sc in scenes}):
        cand = sorted((sc for sc in scenes if sc["tile"] == tile),
                      key=lambda sc: (sc["nodata"] > 0.5, sc["cloud"], sc["id"]))
        chosen = cand[:1] if cand and cand[0]["nodata"] <= 0.5 else cand[:2]
        for sc in chosen:
            out.append(Item(sc["id"], sc["href"], sc["datetime"], sc["datetime"][:4], "s2", sc["epsg"],
                            sc["bbox"], rank, tuple(colour), feather_m))
    return out


def mean_chroma(path: Path) -> float:
    """Mean (max - min) over RGB of a 96 x 96 preview of an item, nodata excluded.

    NAIP quads around the Nevada test range were delivered washed out to
    near grey (about 2-10, against 15-40 for normal desert imagery).
    """
    import rasterio
    with rasterio.open(path) as d:
        a = d.read([1, 2, 3], out_shape=(3, 96, 96)).astype(np.float64)
    m = a.sum(0) > 0
    return float((a.max(0) - a.min(0))[m].mean()) if m.any() else 0.0


def inside_any(bbox: list[float], others: list[list[float]]) -> bool:
    """Whether every corner of bbox lies in one of the other boxes."""
    w, s, e, n = bbox
    return all(any(o[0] <= x <= o[2] and o[1] <= y <= o[3] for o in others)
               for x, y in ((w, s), (w, n), (e, s), (e, n)))
