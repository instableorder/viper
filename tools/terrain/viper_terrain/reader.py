"""Read a baked theatre (Python side, for checks and tools).

Height queries follow the runtime exactly: the finest sim level present
wins, and each cell is two triangles split along its north-west to
south-east diagonal.
"""
from __future__ import annotations

import struct
from functools import lru_cache
from pathlib import Path

import numpy as np

from .geoid import GeoidGrid
from .pack import Pack
from .heights import tri_interp
from .tilefile import QUANTUM, decode
from .tiling import CELLS, Rect, TileKey, span_deg, tile_at


class TheatreReader:
    def __init__(self, root: Path):
        self.root = Path(root)
        self.rects: list[Rect] = []
        self.sim_level = 0
        for line in (self.root / "theatre.vtx").read_text().splitlines():
            w = line.split()
            if not w:
                continue
            if w[0] == "sim_level":
                self.sim_level = int(w[1])
            elif w[0] == "height":
                z, x0, y0, x1, y1 = map(int, w[1:6])
                self.rects.append(Rect(z, x0, y0, x1, y1))
        b = (self.root / "geoid.vgd").read_bytes()
        n, w_, step, rows, cols = struct.unpack_from("<dddII", b, 4)
        vals = np.frombuffer(b, "<f4", rows * cols, 4 + 32).reshape(rows, cols)
        self.geoid = GeoidGrid(n, w_, step, vals)
        self.sim_levels = sorted({r.z for r in self.rects if r.z >= self.sim_level}, reverse=True)
        self.packs: dict[int, Pack] = {}

    def tile_bytes(self, key: TileKey) -> bytes | None:
        """A height tile's bytes, from its level's pack (format 2) or its loose
        file (format 1)."""
        pack = self.packs.get(key.z)
        if pack is None:
            pp = self.root / "height" / f"{key.z}.vpk"
            if pp.exists():
                pack = self.packs[key.z] = Pack(pp)
        if pack is not None:
            return pack.read(key.x, key.y)
        p = self.root / "height" / key.rel_path("vht")
        return p.read_bytes() if p.exists() else None

    @lru_cache(maxsize=4096)
    def tile(self, key: TileKey):
        b = self.tile_bytes(key)
        return decode(b) if b is not None else None

    def has(self, key: TileKey) -> bool:
        return any(r.contains(key) for r in self.rects)

    def ellipsoid_height(self, lat: float, lon: float) -> tuple[float, int]:
        for z in self.sim_levels:
            k = tile_at(z, lat, lon)
            if not self.has(k):
                continue
            t = self.tile(k)
            s = span_deg(z)
            u = ((lon + 180.0) / s - k.x) * CELLS
            v = ((90.0 - lat) / s - k.y) * CELLS
            q = t.q.astype(np.float64) / QUANTUM
            return float(tri_interp(q, np.array([u]), np.array([v]))[0]), z
        raise KeyError(f"no sim tile at {lat}, {lon}")

    def msl_height(self, lat: float, lon: float) -> tuple[float, int]:
        h, z = self.ellipsoid_height(lat, lon)
        return h - float(self.geoid.undulation(np.array([lat]), np.array([lon]))[0]), z
