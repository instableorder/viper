"""Elevation sampling from 3DEP rasters (orthometric heights, metres).

Two kinds of source:

* geographic mosaics (3DEP 1/3 arc-second, NAD83 lat/lon, 1x1 degree files),
* projected tiles (3DEP 1 m, UTM NAD83, 10x10 km files).

Both are sampled bilinearly at the requested points with pixel-is-area
centres. Reads go through rasterio windows, so only the blocks a tile needs
are decoded. Results depend only on the input bytes and numpy's IEEE double
arithmetic, so re-running a bake gives identical numbers.
"""
from __future__ import annotations

from pathlib import Path

import numpy as np
import rasterio
from rasterio.windows import Window


class Raster:
    """One raster file with bilinear point sampling in its own CRS."""

    def __init__(self, path: Path):
        self.path = path
        self.ds = rasterio.open(path)
        t = self.ds.transform
        self.x0, self.dx, self.y0, self.dy = t.c, t.a, t.f, t.e  # dy < 0
        self.nodata = self.ds.nodata
        self.crs = self.ds.crs

    def bounds_xy(self):
        b = self.ds.bounds
        return b.left, b.bottom, b.right, b.top

    def sample(self, x: np.ndarray, y: np.ndarray) -> np.ndarray:
        """Bilinear sample at CRS coordinates; NaN where outside or nodata."""
        col = (x - self.x0) / self.dx - 0.5
        row = (y - self.y0) / self.dy - 0.5
        out = np.full(x.shape, np.nan)
        inside = (col >= 0) & (row >= 0) & (col <= self.ds.width - 1) & (row <= self.ds.height - 1)
        if not inside.any():
            return out
        c0 = int(np.floor(col[inside].min()))
        r0 = int(np.floor(row[inside].min()))
        c1 = min(int(np.floor(col[inside].max())) + 2, self.ds.width)
        r1 = min(int(np.floor(row[inside].max())) + 2, self.ds.height)
        a = self.ds.read(1, window=Window(c0, r0, c1 - c0, r1 - r0)).astype(np.float64)
        if self.nodata is not None:
            a[a == self.nodata] = np.nan
        a[a < -1000.0] = np.nan  # guard against odd nodata encodings
        ci = col[inside] - c0
        ri = row[inside] - r0
        i = np.minimum(np.floor(ri).astype(np.int64), a.shape[0] - 2)
        j = np.minimum(np.floor(ci).astype(np.int64), a.shape[1] - 2)
        i = np.maximum(i, 0)
        j = np.maximum(j, 0)
        fr = ri - i
        fc = ci - j
        top = a[i, j] + fc * (a[i, j + 1] - a[i, j])
        bot = a[i + 1, j] + fc * (a[i + 1, j + 1] - a[i + 1, j])
        out[inside] = top + fr * (bot - top)
        return out


class Mosaic:
    """Several rasters in one CRS; first file with a valid sample wins."""

    def __init__(self, paths: list[Path], to_crs=None):
        self.rasters = [Raster(p) for p in paths]
        self._tf = None
        if to_crs is not None:
            from pyproj import Transformer
            self._tf = Transformer.from_crs("EPSG:4269", self.rasters[0].crs, always_xy=True)

    def sample_lonlat(self, lon: np.ndarray, lat: np.ndarray) -> np.ndarray:
        if self._tf is not None:
            x, y = self._tf.transform(lon, lat)
            x = np.asarray(x, np.float64)
            y = np.asarray(y, np.float64)
        else:
            x, y = lon, lat
        out = np.full(np.shape(lon), np.nan)
        for r in self.rasters:
            l, b, rr, t = r.bounds_xy()
            todo = np.isnan(out) & (x >= l) & (x <= rr) & (y >= b) & (y <= t)
            if todo.any():
                out[todo] = r.sample(x[todo], y[todo])
        return out
