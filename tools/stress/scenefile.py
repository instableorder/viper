"""The stress scene file (format version 1): reader and writer.

The same layout as engine/render/include/viper/render/stress_scene.hpp, which
documents it; the C++ reader is the one that loads it. Little endian, no
padding:

    header   8s magic "VSCENE01", u32 version, u32 flags (0),
             f64 latitude, f64 longitude, f64 height (anchor; degrees, m),
             f64 m per degree of latitude, f64 m per degree of longitude,
             u64 seed, u32 buildings, u32 ribbons, u32 trees, u32 0
    building f32 east, f32 north, f32 height, u32 n, n x (f32 x, f32 y)
    ribbon   u32 kind (0 road, 1 waterway), f32 width, u32 n, n x (f32 east, f32 north)
    tree     f32 east, f32 north, f32 scale, f32 yaw
    trailer  u64 FNV-1a 64 of every byte before it

East and north are metres from the anchor in the projection the header states.
Stdlib only.
"""
from __future__ import annotations

import struct
import sys
from dataclasses import dataclass, field

MAGIC = b"VSCENE01"
VERSION = 1
ROAD = 0
WATERWAY = 1

_HEADER = struct.Struct("<8sIIdddddQIIII")
FNV_OFFSET = 0xCBF29CE484222325
FNV_PRIME = 0x100000001B3
_MASK = 0xFFFFFFFFFFFFFFFF


def fnv1a64(data: bytes | memoryview) -> int:
    h = FNV_OFFSET
    for b in data:
        h = ((h ^ b) * FNV_PRIME) & _MASK
    return h


@dataclass
class Anchor:
    latitude: float
    longitude: float
    height: float
    m_per_deg_lat: float
    m_per_deg_lon: float


@dataclass
class Building:
    east: float
    north: float
    height: float
    ring: list[tuple[float, float]]  # metres from (east, north), open


@dataclass
class Ribbon:
    kind: int
    width: float
    points: list[tuple[float, float]]


@dataclass
class Scene:
    anchor: Anchor
    seed: int = 0
    buildings: list[Building] = field(default_factory=list)
    ribbons: list[Ribbon] = field(default_factory=list)
    # (east, north, scale, yaw)
    trees: list[tuple[float, float, float, float]] = field(default_factory=list)


def _f32(values) -> bytes:
    # struct, not array('f'): the layout must not depend on the host's byte order.
    return struct.pack(f"<{len(values)}f", *values)


def write_scene(scene: Scene) -> bytes:
    a = scene.anchor
    out = bytearray(_HEADER.pack(MAGIC, VERSION, 0, a.latitude, a.longitude, a.height, a.m_per_deg_lat,
                                 a.m_per_deg_lon, scene.seed, len(scene.buildings), len(scene.ribbons),
                                 len(scene.trees), 0))
    for b in scene.buildings:
        out += struct.pack("<fffI", b.east, b.north, b.height, len(b.ring))
        out += _f32([c for p in b.ring for c in p])
    for r in scene.ribbons:
        out += struct.pack("<IfI", r.kind, r.width, len(r.points))
        out += _f32([c for p in r.points for c in p])
    # Trees are most of the file: one pack call per chunk.
    step = 65536
    for i in range(0, len(scene.trees), step):
        chunk = scene.trees[i:i + step]
        out += _f32([c for t in chunk for c in t])
    out += struct.pack("<Q", fnv1a64(out))
    return bytes(out)


def read_scene(data: bytes) -> Scene:
    """Raises ValueError for anything that is not a version 1 scene file."""
    if len(data) < _HEADER.size + 8 or data[:8] != MAGIC:
        raise ValueError("not a stress scene file")
    (want,) = struct.unpack_from("<Q", data, len(data) - 8)
    if fnv1a64(memoryview(data)[:-8]) != want:
        raise ValueError("checksum mismatch")
    (_, version, _flags, lat, lon, height, mlat, mlon, seed, nb, nr, nt, _r) = _HEADER.unpack_from(data)
    if version != VERSION:
        raise ValueError(f"version {version}")
    s = Scene(Anchor(lat, lon, height, mlat, mlon), seed)
    off = _HEADER.size
    for _ in range(nb):
        e, n, h, k = struct.unpack_from("<fffI", data, off)
        off += 16
        v = struct.unpack_from(f"<{2 * k}f", data, off)
        off += 8 * k
        s.buildings.append(Building(e, n, h, list(zip(v[0::2], v[1::2]))))
    for _ in range(nr):
        kind, w, k = struct.unpack_from("<IfI", data, off)
        off += 12
        v = struct.unpack_from(f"<{2 * k}f", data, off)
        off += 8 * k
        s.ribbons.append(Ribbon(kind, w, list(zip(v[0::2], v[1::2]))))
    if off + 16 * nt + 8 != len(data):
        raise ValueError("the records do not match the header's counts")
    v = struct.unpack_from(f"<{4 * nt}f", data, off)
    s.trees = list(zip(v[0::4], v[1::4], v[2::4], v[3::4]))
    return s


if sys.byteorder != "little":  # pragma: no cover
    # struct's "<" is explicit everywhere above; nothing relies on the host order.
    pass
