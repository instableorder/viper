"""Geoid layer: orthometric (NAVD88) to WGS-84 ellipsoid heights (DR-03).

3DEP and FAA heights are NAVD88. The sim stores ellipsoid heights, so the
bake adds the geoid undulation N once (h = H + N), using NOAA's GEOID18
hybrid model, the geoid that defines NAVD88 in the conterminous US. The bake
also writes the grid it used into the theatre (geoid.vgd), so the sim can
turn an ellipsoid height back into a height above mean sea level with the
very same numbers.

NAD83(2011), the frame of GEOID18, 3DEP and FAA data, is treated as WGS-84:
the two differ by about 1 to 1.5 m in Nevada, which is below the accuracy of
the 10 m data and consistent across every source the bake uses.

geoid.vgd (little-endian): magic b"VGD1", f64 north, f64 west, f64 step
(degrees), u32 rows, u32 cols, then rows*cols f32 undulations in metres,
row-major from the north-west node. Values are interpolated bilinearly.
"""
from __future__ import annotations

import struct
from dataclasses import dataclass
from pathlib import Path

import numpy as np

STEP = 1.0 / 60.0   # GEOID18 node spacing: one arc-minute


@dataclass
class GeoidGrid:
    north: float
    west: float
    step: float
    values: np.ndarray  # (rows, cols) float32

    def undulation(self, lat: np.ndarray, lon: np.ndarray) -> np.ndarray:
        r = (self.north - np.asarray(lat, np.float64)) / self.step
        c = (np.asarray(lon, np.float64) - self.west) / self.step
        rows, cols = self.values.shape
        r = np.clip(r, 0.0, rows - 1.000001)
        c = np.clip(c, 0.0, cols - 1.000001)
        i = np.floor(r).astype(np.int64)
        j = np.floor(c).astype(np.int64)
        fr = r - i
        fc = c - j
        v = self.values.astype(np.float64)
        top = v[i, j] + fc * (v[i, j + 1] - v[i, j])
        bot = v[i + 1, j] + fc * (v[i + 1, j + 1] - v[i + 1, j])
        return top + fr * (bot - top)

    def write(self, path: Path) -> None:
        rows, cols = self.values.shape
        head = b"VGD1" + struct.pack("<dddII", self.north, self.west, self.step, rows, cols)
        path.write_bytes(head + self.values.astype("<f4").tobytes())


def from_geoid18(tif: Path, south: float, north: float, west: float, east: float, margin: int = 2) -> GeoidGrid:
    """Cut the theatre box (plus a margin of nodes) out of us_noaa_g2018u0.tif."""
    import rasterio
    with rasterio.open(tif) as ds:
        # Pixel-is-point grid with longitudes 0..360; node (r, c) at
        # lat = top - (r + 0.5) * res, lon = left + (c + 0.5) * res.
        t = ds.transform
        res = t.a
        lat0 = t.f - 0.5 * res
        lon0 = t.c + 0.5 * res - 360.0
        r0 = int(np.floor((lat0 - north) / res + 1e-9)) - margin
        r1 = int(np.ceil((lat0 - south) / res - 1e-9)) + margin
        c0 = int(np.floor((west - lon0) / res + 1e-9)) - margin
        c1 = int(np.ceil((east - lon0) / res - 1e-9)) + margin
        win = rasterio.windows.Window(c0, r0, c1 - c0 + 1, r1 - r0 + 1)
        vals = ds.read(1, window=win).astype(np.float32)
    # Node coordinates are whole arc-minutes; snap so they are exact.
    n = round((lat0 - r0 * res) * 60.0) / 60.0
    w = round((lon0 + c0 * res) * 60.0) / 60.0
    return GeoidGrid(n, w, STEP, vals)
