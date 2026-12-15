"""Height-tile generation: DEM sampling, geoid, runways, materials, maxima."""
from __future__ import annotations

import numpy as np

from . import airfields, materials
from .dem import Mosaic
from .geoid import GeoidGrid
from .tiling import BLOCK, BLOCKS, CELLS, POSTS, Rect, TileKey, cell_centre_lonlat, post_lonlat
from .tilefile import QUANTUM, quantize


class Inputs:
    """Opened per worker process (rasterio handles do not cross processes)."""

    def __init__(self, cfg: dict, paths: dict):
        t = cfg["theatre"]
        self.box = (t["south"], t["north"], t["west"], t["east"])
        self.dem13 = Mosaic(paths["dem13"])
        self.dem1m = {name: Mosaic(p, to_crs=True) for name, p in paths["dem1m"].items()}
        self.worldcover = Mosaic(paths["worldcover"]) if paths["worldcover"] else None
        self.geoid: GeoidGrid = paths["geoid_grid"]
        self.runways: list[airfields.Runway] = paths["runways"]

    def clamp(self, lon, lat):
        s, n, w, e = self.box
        return np.clip(lon, w, e), np.clip(lat, s, n)

    def orthometric(self, lon, lat, detail: str | None) -> np.ndarray:
        lon_c, lat_c = self.clamp(lon, lat)
        h = np.full(lon.shape, np.nan)
        if detail is not None and detail in self.dem1m:
            h = self.dem1m[detail].sample_lonlat(lon_c, lat_c)
        gap = np.isnan(h)
        if gap.any():
            h[gap] = self.dem13.sample_lonlat(lon_c[gap], lat_c[gap])
        if np.isnan(h).any():
            bad = np.argwhere(np.isnan(h))[0]
            raise RuntimeError(f"no elevation data at lon {lon.flat[bad[0]]}, lat {lat.flat[bad[0]]}")
        return h

    def material(self, key: TileKey) -> np.ndarray:
        lon, lat = cell_centre_lonlat(key)
        LON, LAT = np.meshgrid(lon, lat)
        LONc, LATc = self.clamp(LON, LAT)
        out = np.full((CELLS, CELLS), materials.UNKNOWN, np.uint8)
        if self.worldcover is not None:
            wc = nearest_class(self.worldcover, LONc, LATc)
            lut = np.zeros(256, np.uint8)
            for k, v in materials.WORLDCOVER.items():
                lut[k] = v
            out = lut[wc]
        if self.runways:
            out[airfields.paved(self.runways, LAT, LON)] = materials.RUNWAY
        return out


def nearest_class(m: Mosaic, lon, lat) -> np.ndarray:
    out = np.zeros(lon.shape, np.uint8)
    done = np.zeros(lon.shape, bool)
    for r in m.rasters:
        l, b, rr, t = r.bounds_xy()
        todo = ~done & (lon >= l) & (lon < rr) & (lat > b) & (lat <= t)
        if not todo.any():
            continue
        col = np.floor((lon[todo] - r.x0) / r.dx).astype(np.int64)
        row = np.floor((lat[todo] - r.y0) / r.dy).astype(np.int64)
        from rasterio.windows import Window
        c0, r0 = col.min(), row.min()
        a = r.ds.read(1, window=Window(int(c0), int(r0), int(col.max() - c0 + 1), int(row.max() - r0 + 1)))
        out[todo] = a[row - r0, col - c0]
        done |= todo
    return out


def base_heights(inp: Inputs, key: TileKey, detail: str | None = None) -> np.ndarray:
    """Ellipsoid heights (m) at a tile's posts, before feathering."""
    lon, lat = post_lonlat(key)
    LON, LAT = np.meshgrid(lon, lat)
    H = inp.orthometric(LON, LAT, detail)
    h = H + inp.geoid.undulation(LAT, LON)
    if inp.runways:
        h = airfields.apply(inp.runways, LAT, LON, h, inp.geoid)
    return h


# --- surface interpolation shared with the C++ runtime --------------------

def tri_interp(q: np.ndarray, u: np.ndarray, v: np.ndarray) -> np.ndarray:
    """Triangle interpolation on a post grid; u east, v south, in cells.

    Each cell is split along its north-west to south-east diagonal, exactly
    as engine/terrain does, so the bake and the sim agree on the surface.
    """
    i = np.clip(np.floor(v).astype(np.int64), 0, q.shape[0] - 2)
    j = np.clip(np.floor(u).astype(np.int64), 0, q.shape[1] - 2)
    fv = v - i
    fu = u - j
    h00 = q[i, j]
    h10 = q[i, j + 1]   # east
    h01 = q[i + 1, j]   # south
    h11 = q[i + 1, j + 1]
    upper = fu >= fv
    return np.where(upper, h00 + fu * (h10 - h00) + fv * (h11 - h10),
                    h00 + fv * (h01 - h00) + fu * (h11 - h01))


class LevelMosaic:
    """All tiles of one level in one post array (shared edge posts once)."""

    def __init__(self, rect: Rect):
        self.rect = rect
        ny = (rect.y1 - rect.y0 + 1) * CELLS + 1
        nx = (rect.x1 - rect.x0 + 1) * CELLS + 1
        self.q = np.zeros((ny, nx), np.int32)

    def put(self, key: TileKey, q: np.ndarray) -> None:
        r0 = (key.y - self.rect.y0) * CELLS
        c0 = (key.x - self.rect.x0) * CELLS
        self.q[r0:r0 + POSTS, c0:c0 + POSTS] = q

    def get(self, key: TileKey) -> np.ndarray:
        r0 = (key.y - self.rect.y0) * CELLS
        c0 = (key.x - self.rect.x0) * CELLS
        return self.q[r0:r0 + POSTS, c0:c0 + POSTS].copy()

    def height_m(self, lon: np.ndarray, lat: np.ndarray) -> np.ndarray:
        """Surface height (m) at points, from just the posts they need."""
        from .tiling import span_deg
        s = span_deg(self.rect.z)
        u = ((lon + 180.0) / s - self.rect.x0) * CELLS
        v = ((90.0 - lat) / s - self.rect.y0) * CELLS
        i0 = max(int(np.floor(v.min())) - 1, 0)
        j0 = max(int(np.floor(u.min())) - 1, 0)
        i1 = min(int(np.floor(v.max())) + 3, self.q.shape[0])
        j1 = min(int(np.floor(u.max())) + 3, self.q.shape[1])
        sub = self.q[i0:i1, j0:j1].astype(np.float64) / QUANTUM
        return tri_interp(sub, u - j0, v - i0)

    def block_max(self) -> np.ndarray:
        """Undilated max per 16x16-cell block (block posts inclusive)."""
        ny, nx = self.q.shape
        by, bx = (ny - 1) // BLOCK, (nx - 1) // BLOCK
        m = np.full((by, bx), np.iinfo(np.int32).min, np.int64)
        for dy in range(BLOCK + 1):
            for dx in range(BLOCK + 1):
                sub = self.q[dy:dy + by * BLOCK:BLOCK, dx:dx + bx * BLOCK:BLOCK]
                m = np.maximum(m, sub[:by, :bx])
        return m


def dilate(m: np.ndarray) -> np.ndarray:
    p = np.pad(m, 1, mode="edge")
    out = m.copy()
    for dy in (0, 1, 2):
        for dx in (0, 1, 2):
            out = np.maximum(out, p[dy:dy + m.shape[0], dx:dx + m.shape[1]])
    return out


def fold_detail_into(base_blocks: np.ndarray, base: Rect, detail: LevelMosaic) -> None:
    """Raise base-level block maxima by the detail posts inside each block."""
    r = 1 << (detail.rect.z - base.z)
    cells_per_block = BLOCK * r
    ny, nx = detail.q.shape
    # Global detail post index of the mosaic origin, relative to the base rect origin.
    gy0 = (detail.rect.y0 - base.y0 * r) * CELLS
    gx0 = (detail.rect.x0 - base.x0 * r) * CELLS
    rows = (gy0 + np.arange(ny)) // cells_per_block
    cols = (gx0 + np.arange(nx)) // cells_per_block
    rows = np.clip(rows, 0, base_blocks.shape[0] - 1)
    cols = np.clip(cols, 0, base_blocks.shape[1] - 1)
    # Reduce detail posts per (row-block, col-block) with a two-step max.
    row_ids, row_start = np.unique(rows, return_index=True)
    col_ids, col_start = np.unique(cols, return_index=True)
    red_r = np.maximum.reduceat(detail.q, row_start, axis=0)
    red = np.maximum.reduceat(red_r, col_start, axis=1)
    for a, ry in enumerate(row_ids):
        for b, cx in enumerate(col_ids):
            base_blocks[ry, cx] = max(base_blocks[ry, cx], int(red[a, b]))


def feather(h_detail: np.ndarray, h_base: np.ndarray, key: TileKey, rect: Rect, posts: int) -> np.ndarray:
    """Blend detail to the base surface over `posts` posts at the rect edge."""
    gy = (key.y - rect.y0) * CELLS + np.arange(POSTS)
    gx = (key.x - rect.x0) * CELLS + np.arange(POSTS)
    ny = (rect.y1 - rect.y0 + 1) * CELLS
    nx = (rect.x1 - rect.x0 + 1) * CELLS
    dy = np.minimum(gy, ny - gy)[:, None]
    dx = np.minimum(gx, nx - gx)[None, :]
    d = np.minimum(dy, dx).astype(np.float64)
    x = np.clip(d / posts, 0.0, 1.0)
    w = x * x * (3.0 - 2.0 * x)
    return w * h_detail + (1.0 - w) * h_base


def tile_from_mosaic(mos: LevelMosaic, blocks_dilated: np.ndarray, key: TileKey, material, sources: list[int]):
    from .tilefile import HeightTile
    q = mos.get(key)
    by = (key.y - mos.rect.y0) * BLOCKS
    bx = (key.x - mos.rect.x0) * BLOCKS
    bm = blocks_dilated[by:by + BLOCKS, bx:bx + BLOCKS].astype(np.int32)
    # Dilated tile max: the max over this tile's dilated blocks covers the
    # tile and a block-wide ring; extend to the full 3x3-tile neighbourhood.
    y0, y1 = max(by - BLOCKS, 0), min(by + 2 * BLOCKS, blocks_dilated.shape[0])
    x0, x1 = max(bx - BLOCKS, 0), min(bx + 2 * BLOCKS, blocks_dilated.shape[1])
    tmax = int(blocks_dilated[y0:y1, x0:x1].max())
    return HeightTile(key, q, bm, tmax, material, sources)
