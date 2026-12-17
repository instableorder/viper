"""Backdrop heights: the ground around the theatre out to the horizon
(terrain plan PR 5, last part).

The theatre's tiles cover its box; the renderer draws the land beyond it
from this one coarse grid, about 600 km each way, so mountains stand on the
horizon instead of a smooth ring. Scenery only: the sim's ground outside
the box stays the ellipsoid (DR-12).

Source: Copernicus DEM GLO-90 (3 arc-seconds, EGM2008 heights), the AWS
Open Data copy, one COG per 1 x 1 degree cell; cells without a file are
sea. Each post is the mean of the source pixels around it (box filter over
one post spacing), then GEOID18 turns it into a height above the ellipsoid.

File (backdrop.vbd), little-endian:

    0   4  magic b"VBD1"
    4   4  u32 columns
    8   4  u32 rows
    12  8  f64 north (degrees, first row)
    20  8  f64 west (degrees, first column)
    28  8  f64 step (degrees between posts, both ways)
    36  4  u32 size of the data after inflating
    40  ...   zlib stream: i16 heights above the ellipsoid (metres),
              row by row from the north, west to east
"""
from __future__ import annotations

import math
import struct
import zlib
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np

MAGIC = b"VBD1"
HEADER = struct.Struct("<4sIIdddI")
GLO90 = "https://copernicus-dem-90m.s3.amazonaws.com"
TITLE = "Copernicus DEM GLO-90 (backdrop beyond the theatre), AWS Open Data"
URL = "https://registry.opendata.aws/copernicus-dem/"
LICENCE = ("Copernicus DEM licence (free use with attribution): (c) DLR e.V. 2010-2014 and "
           "(c) Airbus Defence and Space GmbH 2014-2018 provided under COPERNICUS by the "
           "European Union and ESA")


def box(theatre: dict, reach_km: float) -> tuple[float, float, float, float]:
    """South, north, west, east: the theatre box grown by reach_km, whole degrees."""
    lat_c = 0.5 * (theatre["south"] + theatre["north"])
    dlat = reach_km / 111.32
    dlon = reach_km / (111.32 * max(math.cos(math.radians(lat_c)), 0.2))
    return (math.floor(theatre["south"] - dlat), math.ceil(theatre["north"] + dlat),
            math.floor(theatre["west"] - dlon), math.ceil(theatre["east"] + dlon))


def cell_name(lat: int, lon: int) -> str:
    ns = f"N{lat:02d}" if lat >= 0 else f"S{-lat:02d}"
    ew = f"E{lon:03d}" if lon >= 0 else f"W{-lon:03d}"
    return f"Copernicus_DSM_COG_30_{ns}_00_{ew}_00_DEM"


def fetch(cache, south: int, north: int, west: int, east: int, jobs: int = 8):
    """Download every GLO-90 cell in the box; returns {(lat, lon): path} and the records.
    Cells the bucket does not have (open sea) are skipped."""
    import urllib.error

    cells = [(lat, lon) for lat in range(south, north) for lon in range(west, east)]

    def one(c):
        name = cell_name(*c)
        try:
            rec = cache.fetch(f"{GLO90}/{name}/{name}.tif", f"glo90/{name}.tif")
        except urllib.error.HTTPError as e:
            if e.code in (403, 404):
                return c, None
            raise
        return c, rec

    out, recs = {}, []
    with ThreadPoolExecutor(jobs) as ex:
        for c, rec in ex.map(one, cells):
            if rec is not None:
                out[c] = cache.path(rec)
                recs.append(rec)
    return out, recs


def grid(files: dict, geoid, south: int, north: int, west: int, east: int,
         step_arcsec: int) -> tuple[np.ndarray, float]:
    """Heights above the ellipsoid on posts every step_arcsec, from north-west."""
    import rasterio

    per_deg = 3600 // step_arcsec
    rows = (north - south) * per_deg + 1
    cols = (east - west) * per_deg + 1
    step = 1.0 / per_deg
    h = np.zeros((rows, cols), np.float64)
    # GLO-90 cells: 1200 x 1200 pixels of 3" (pixel-is-area); a post takes
    # the mean of the pixels within half a step of it.
    k = step_arcsec // 3
    for (lat, lon), path in sorted(files.items()):
        with rasterio.open(path) as ds:
            a = ds.read(1).astype(np.float64)
        ny, nx = a.shape
        if nx != 1200:  # high latitudes have fewer columns; stretch to 1200
            a = np.repeat(a, 1200 // nx, axis=1)
        if a.shape != (1200, 1200):
            raise ValueError(f"{path}: unexpected size {a.shape}")
        a[~np.isfinite(a) | (a < -1000.0)] = 0.0
        # Pad by half a post with edge values, then block means centred on posts.
        half = k // 2
        n = 1200 // k + 1
        p = np.pad(a, ((half, n * k - 1200 - half), (half, n * k - 1200 - half)), mode="edge")
        means = p.reshape(n, k, n, k).mean(axis=(1, 3))
        r0 = (north - (lat + 1)) * per_deg
        c0 = (lon - west) * per_deg
        h[r0:r0 + n, c0:c0 + n] = means
    lat = north - np.arange(rows) * step
    lon = west + np.arange(cols) * step
    LON, LAT = np.meshgrid(lon, lat)
    h += geoid.undulation(LAT, LON)
    return h, step


def write(path: Path, h: np.ndarray, north: float, west: float, step: float) -> None:
    q = np.clip(np.rint(h), -32768, 32767).astype("<i2")
    data = q.tobytes()
    path.write_bytes(HEADER.pack(MAGIC, h.shape[1], h.shape[0], north, west, step, len(data))
                     + zlib.compress(data, 9))


def read(path: Path) -> tuple[np.ndarray, float, float, float]:
    b = path.read_bytes()
    magic, cols, rows, north, west, step, n = HEADER.unpack_from(b)
    if magic != MAGIC:
        raise ValueError(f"{path}: not a backdrop file")
    data = zlib.decompress(b[HEADER.size:])
    if len(data) != n or n != rows * cols * 2:
        raise ValueError(f"{path}: size mismatch")
    return np.frombuffer(data, "<i2").reshape(rows, cols), north, west, step
