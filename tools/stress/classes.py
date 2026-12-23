"""Surface classes of a baked theatre, read without numpy.

A theatre's height tiles (tools/terrain/viper_terrain/tilefile.py) carry one
class per cell, 256 x 256 per tile, at the sim level; this reads that layer
only (the tile header, one zlib stream, a slice), from the level's pack
(`height/<z>.vpk`, theatre format 2) or a loose `height/<z>/<x>/<y>.vht`
(format 1). Stdlib only.
"""
from __future__ import annotations

import struct
import zlib
from collections import OrderedDict
from pathlib import Path

CELLS = 256
POSTS = CELLS + 1
BLOCKS = 16
MATERIAL_OFFSET = 2 * POSTS * POSTS + 4 * BLOCKS * BLOCKS  # in the decompressed payload
_PACK_HEADER = struct.Struct("<4sIII")
_PACK_ENTRY = struct.Struct("<IIQQ")


class TheatreClasses:
    def __init__(self, root: Path, cache_tiles: int = 512):
        self.root = Path(root)
        self.sim_level = 0
        for line in (self.root / "theatre.vtx").read_text(encoding="utf-8").splitlines():
            words = line.split()
            if len(words) == 2 and words[0] == "sim_level":
                self.sim_level = int(words[1])
        if self.sim_level <= 0:
            raise ValueError(f"{root}: theatre.vtx names no sim_level")
        self.span = 180.0 / (1 << self.sim_level)
        self._index: dict[tuple[int, int], tuple[int, int]] | None = None
        self._pack = self.root / "height" / f"{self.sim_level}.vpk"
        if self._pack.exists():
            with open(self._pack, "rb") as f:
                magic, _z, n, _ = _PACK_HEADER.unpack(f.read(_PACK_HEADER.size))
                if magic != b"VPK1":
                    raise ValueError(f"{self._pack}: not a tile pack")
                raw = f.read(_PACK_ENTRY.size * n)
            self._index = {(x, y): (off, size) for x, y, off, size in _PACK_ENTRY.iter_unpack(raw)}
        self._tiles: OrderedDict[tuple[int, int], bytes | None] = OrderedDict()
        self._capacity = cache_tiles

    def _tile_bytes(self, x: int, y: int) -> bytes | None:
        if self._index is not None:
            entry = self._index.get((x, y))
            if entry is None:
                return None
            with open(self._pack, "rb") as f:
                f.seek(entry[0])
                return f.read(entry[1])
        path = self.root / "height" / str(self.sim_level) / str(x) / f"{y}.vht"
        return path.read_bytes() if path.exists() else None

    def _materials(self, x: int, y: int) -> bytes | None:
        key = (x, y)
        if key in self._tiles:
            self._tiles.move_to_end(key)
            return self._tiles[key]
        mats = decode_materials(self._tile_bytes(x, y))
        self._tiles[key] = mats
        if len(self._tiles) > self._capacity:
            self._tiles.popitem(last=False)
        return mats

    def class_at(self, lat: float, lon: float) -> int:
        """The surface class (material.hpp) at a point; 0 (unknown) off the theatre's tiles."""
        gx = (lon + 180.0) / self.span * CELLS
        gy = (90.0 - lat) / self.span * CELLS
        if gx < 0.0 or gy < 0.0:
            return 0
        ix, iy = int(gx), int(gy)
        mats = self._materials(ix // CELLS, iy // CELLS)
        return 0 if mats is None else mats[(iy % CELLS) * CELLS + (ix % CELLS)]


def decode_materials(tile: bytes | None) -> bytes | None:
    """The 256 x 256 class layer of a height tile (.vht), None if it has none."""
    if tile is None or tile[:4] != b"VHT1":
        return None
    flags = tile[7]
    if not flags & 1:
        return None
    (n_sources,) = struct.unpack_from("<H", tile, 32)
    off = 34 + 2 * n_sources
    size, csize, _hash = struct.unpack_from("<IIQ", tile, off)
    payload = zlib.decompress(tile[off + 16:off + 16 + csize])
    if len(payload) != size or len(payload) < MATERIAL_OFFSET + CELLS * CELLS:
        raise ValueError("height tile payload is damaged")
    return payload[MATERIAL_OFFSET:MATERIAL_OFFSET + CELLS * CELLS]
