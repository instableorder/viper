"""Viper height tile (.vht), format version 1. Little-endian throughout.

    off  size  field
    0    4     magic b"VHT1"
    4    2     u16 format version (1)
    6    1     u8  level z
    7    1     u8  flags (bit 0: material layer present)
    8    4     u32 x
    12   4     u32 y
    16   2     u16 posts per side (257)
    18   2     u16 cells per max-height block side (16)
    20   4     i32 height base, 1/16 m above the WGS-84 ellipsoid
    24   4     i32 min height in this tile, 1/16 m
    28   4     i32 max height over this tile and its 8 neighbours,
                   finer levels included (for ray marching), 1/16 m
    32   2     u16 number of sources n
    34   2n    u16 source ids (rows of the theatre's source table)
    ..   4     u32 payload size
    ..   4     u32 compressed payload size
    ..   8     u64 FNV-1a 64 of the uncompressed payload
    ..         zlib stream of the payload

Payload:
    heights   posts*posts u16 residuals, stored as all low bytes then all high
              bytes. Each residual is q - p (mod 2**16) where q is the sample
              in 1/16 m relative to base and p the prediction a + b - c from
              the west (a), north (b) and north-west (c) samples (a or b alone
              on the first row and column, 0 for the first sample).
    blockmax  16*16 i32, max height in 1/16 m per 16x16-cell block, over the
              block and its 8 neighbours (crossing tile edges), finer levels
              included.
    material  256*256 u8 surface class per cell (only if flag bit 0).
"""
from __future__ import annotations

import struct
import zlib
from dataclasses import dataclass, field

import numpy as np

from .tiling import BLOCK, BLOCKS, CELLS, POSTS, TileKey

MAGIC = b"VHT1"
VERSION = 1
QUANTUM = 16  # samples per metre
FNV_OFFSET = 0xCBF29CE484222325
FNV_PRIME = 0x100000001B3


@dataclass
class HeightTile:
    key: TileKey
    q: np.ndarray                 # (POSTS, POSTS) int32, absolute heights in 1/16 m
    blockmax: np.ndarray          # (BLOCKS, BLOCKS) int32, dilated, 1/16 m
    tilemax: int                  # dilated, 1/16 m
    material: np.ndarray | None   # (CELLS, CELLS) uint8
    sources: list[int] = field(default_factory=list)

    def heights_m(self) -> np.ndarray:
        return self.q.astype(np.float64) / QUANTUM


def quantize(h_m: np.ndarray) -> np.ndarray:
    return np.floor(h_m * QUANTUM + 0.5).astype(np.int32)


def _residuals(r: np.ndarray) -> np.ndarray:
    r = r.astype(np.int64)
    p = np.zeros_like(r)
    p[0, 1:] = r[0, :-1]
    p[1:, 0] = r[:-1, 0]
    p[1:, 1:] = r[1:, :-1] + r[:-1, 1:] - r[:-1, :-1]
    return ((r - p) & 0xFFFF).astype(np.uint16)


def _unresiduals(d: np.ndarray) -> np.ndarray:
    n = d.shape[0]
    r = np.zeros((n, n), dtype=np.int64)
    d = d.astype(np.int64)
    r[0, :] = np.cumsum(d[0, :]) & 0xFFFF
    r[:, 0] = np.cumsum(d[:, 0]) & 0xFFFF
    for i in range(1, n):
        # r[i, j] = d + r[i, j-1] + r[i-1, j] - r[i-1, j-1]; telescopes along the row.
        r[i, 1:] = (np.cumsum(d[i, 1:] + r[i - 1, 1:] - r[i - 1, :-1]) + r[i, 0]) & 0xFFFF
    return r


def encode(t: HeightTile) -> bytes:
    assert t.q.shape == (POSTS, POSTS) and t.blockmax.shape == (BLOCKS, BLOCKS)
    base = int(t.q.min())
    rel = t.q.astype(np.int64) - base
    if int(rel.max()) > 0xFFFF:
        raise ValueError(f"{t.key}: height range {rel.max() / QUANTUM:.1f} m exceeds 4096 m")
    res = _residuals(rel)
    payload = bytearray()
    payload += (res & 0xFF).astype(np.uint8).tobytes()
    payload += (res >> 8).astype(np.uint8).tobytes()
    payload += t.blockmax.astype("<i4").tobytes()
    flags = 0
    if t.material is not None:
        assert t.material.shape == (CELLS, CELLS)
        payload += t.material.astype(np.uint8).tobytes()
        flags |= 1
    payload = bytes(payload)
    comp = zlib.compress(payload, 9)
    head = MAGIC + struct.pack("<HBBIIHHiii", VERSION, t.key.z, flags, t.key.x, t.key.y, POSTS, BLOCK,
                               base, int(t.q.min()), int(t.tilemax))
    head += struct.pack("<H", len(t.sources)) + struct.pack(f"<{len(t.sources)}H", *t.sources)
    head += struct.pack("<IIQ", len(payload), len(comp), fnv1a64(payload))
    return head + comp


def fnv1a64(data: bytes) -> int:
    """FNV-1a 64, the same hash as viper::core::StateHasher."""
    h = FNV_OFFSET
    prime = FNV_PRIME
    mask = 0xFFFFFFFFFFFFFFFF
    for b in data:
        h = ((h ^ b) * prime) & mask
    return h


def decode(buf: bytes) -> HeightTile:
    if buf[:4] != MAGIC:
        raise ValueError("not a VHT1 tile")
    (ver, z, flags, x, y, posts, block, base, _mn, tmax) = struct.unpack_from("<HBBIIHHiii", buf, 4)
    if ver != VERSION or posts != POSTS or block != BLOCK:
        raise ValueError("unsupported tile layout")
    off = 32
    (n,) = struct.unpack_from("<H", buf, off)
    off += 2
    sources = list(struct.unpack_from(f"<{n}H", buf, off))
    off += 2 * n
    size, csize, h = struct.unpack_from("<IIQ", buf, off)
    off += 16
    payload = zlib.decompress(buf[off:off + csize])
    if len(payload) != size or fnv1a64(payload) != h:
        raise ValueError("tile payload corrupt")
    pp = POSTS * POSTS
    lo = np.frombuffer(payload, np.uint8, pp, 0).astype(np.uint16)
    hi = np.frombuffer(payload, np.uint8, pp, pp).astype(np.uint16)
    res = (lo | (hi << 8)).reshape(POSTS, POSTS)
    q = (_unresiduals(res) + base).astype(np.int32)
    o = 2 * pp
    blockmax = np.frombuffer(payload, "<i4", BLOCKS * BLOCKS, o).reshape(BLOCKS, BLOCKS).astype(np.int32)
    o += 4 * BLOCKS * BLOCKS
    mat = None
    if flags & 1:
        mat = np.frombuffer(payload, np.uint8, CELLS * CELLS, o).reshape(CELLS, CELLS).copy()
    return HeightTile(TileKey(z, x, y), q, blockmax, tmax, mat, sources)
