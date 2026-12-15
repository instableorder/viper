"""Geographic quadtree used by every Viper theatre database (DR-12).

A tile at level z spans S = 180 / 2**z degrees of latitude and longitude.
Columns x count east from 180 W, rows y count south from 90 N, so level z
has 2**(z+1) columns and 2**z rows. Every quantity here is exact in binary
floating point (spans are 180 times a power of two), so neighbouring tiles
compute bit-identical coordinates for their shared edge posts.

Height tiles hold POSTS x POSTS samples on the cell corners (257 x 257: 256
cells per side), so a tile's last row and column repeat its neighbour's
first: no cracks, and an interpolation never needs a second tile.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

CELLS = 256
POSTS = CELLS + 1
BLOCK = 16                      # cells per side of a max-height block
BLOCKS = CELLS // BLOCK         # blocks per tile side


def span_deg(z: int) -> float:
    return 180.0 / (1 << z)


@dataclass(frozen=True, order=True)
class TileKey:
    z: int
    x: int
    y: int

    @property
    def west(self) -> float:
        return -180.0 + self.x * span_deg(self.z)

    @property
    def north(self) -> float:
        return 90.0 - self.y * span_deg(self.z)

    @property
    def east(self) -> float:
        return self.west + span_deg(self.z)

    @property
    def south(self) -> float:
        return self.north - span_deg(self.z)

    def parent(self) -> "TileKey":
        return TileKey(self.z - 1, self.x // 2, self.y // 2)

    def children(self) -> list["TileKey"]:
        return [TileKey(self.z + 1, 2 * self.x + dx, 2 * self.y + dy) for dy in (0, 1) for dx in (0, 1)]

    def rel_path(self, ext: str) -> str:
        return f"{self.z}/{self.x}/{self.y}.{ext}"


def tile_at(z: int, lat: float, lon: float) -> TileKey:
    s = span_deg(z)
    return TileKey(z, int(math.floor((lon + 180.0) / s)), int(math.floor((90.0 - lat) / s)))


@dataclass(frozen=True)
class Rect:
    """Inclusive tile range at one level."""
    z: int
    x0: int
    y0: int
    x1: int
    y1: int

    def keys(self) -> list[TileKey]:
        return [TileKey(self.z, x, y) for y in range(self.y0, self.y1 + 1) for x in range(self.x0, self.x1 + 1)]

    def contains(self, k: TileKey) -> bool:
        return k.z == self.z and self.x0 <= k.x <= self.x1 and self.y0 <= k.y <= self.y1

    @property
    def count(self) -> int:
        return (self.x1 - self.x0 + 1) * (self.y1 - self.y0 + 1)


def cover(z: int, south: float, north: float, west: float, east: float) -> Rect:
    """Smallest tile range at level z that covers the box."""
    a = tile_at(z, north, west)
    s = span_deg(z)
    # A box edge exactly on a tile edge does not pull in the next tile.
    x1 = int(math.ceil((east + 180.0) / s)) - 1
    y1 = int(math.ceil((90.0 - south) / s)) - 1
    return Rect(z, a.x, a.y, x1, y1)


def post_lonlat(k: TileKey):
    """Longitudes (POSTS,) and latitudes (POSTS,) of a tile's posts, degrees."""
    import numpy as np
    step = span_deg(k.z) / CELLS
    j = np.arange(POSTS, dtype=np.float64)
    return k.west + j * step, k.north - j * step


def cell_centre_lonlat(k: TileKey, n: int = CELLS):
    import numpy as np
    step = span_deg(k.z) / n
    j = np.arange(n, dtype=np.float64) + 0.5
    return k.west + j * step, k.north - j * step
