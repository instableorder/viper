"""Viper tile pack (.vpk): every tile of one level in one file (theatre format 2).

Little-endian throughout:

    0   4  magic b"VPK1"
    4   4  u32 level z
    8   4  u32 tile count n
    12  4  u32 reserved, 0
    16  24*n  index, sorted by (x, y): u32 x, u32 y, u64 offset, u64 size
    ...      the tiles' bytes (a .vht tile or a .jpg image each), offsets from
             the start of the file

A theatre in format 2 keeps height/<z>.vpk and image/<z>.vpk instead of the
loose height/<z>/<x>/<y>.vht and image/<z>/<x>/<y>.jpg files of format 1.
Thousands of small files become a few large ones; the tiles themselves are
unchanged, so packing is a pure container change.
"""
from __future__ import annotations

import hashlib
import shutil
import struct
from pathlib import Path

MAGIC = b"VPK1"
HEADER = struct.Struct("<4sIII")
ENTRY = struct.Struct("<IIQQ")


def write_pack(path: Path, z: int, tiles: dict[tuple[int, int], bytes | Path]) -> None:
    """Writes a pack from tile bytes or tile files (streamed, so a level of
    any size fits in memory)."""
    keys = sorted(tiles)

    def size(v) -> int:
        return len(v) if isinstance(v, (bytes, bytearray)) else Path(v).stat().st_size

    offset = HEADER.size + ENTRY.size * len(keys)
    index = bytearray()
    for x, y in keys:
        n = size(tiles[(x, y)])
        index += ENTRY.pack(x, y, offset, n)
        offset += n
    tmp = path.with_suffix(".vpk.tmp")
    with open(tmp, "wb") as f:
        f.write(HEADER.pack(MAGIC, z, len(keys), 0))
        f.write(index)
        for k in keys:
            v = tiles[k]
            f.write(v if isinstance(v, (bytes, bytearray)) else Path(v).read_bytes())
    tmp.replace(path)


class Pack:
    """Reads one pack: index at open, tiles on demand."""

    def __init__(self, path: Path):
        self.path = Path(path)
        with open(self.path, "rb") as f:
            magic, self.z, n, _ = HEADER.unpack(f.read(HEADER.size))
            if magic != MAGIC:
                raise ValueError(f"{path}: not a tile pack")
            raw = f.read(ENTRY.size * n)
        self.index: dict[tuple[int, int], tuple[int, int]] = {}
        for i in range(n):
            x, y, off, size = ENTRY.unpack_from(raw, i * ENTRY.size)
            self.index[(x, y)] = (off, size)

    def read(self, x: int, y: int) -> bytes | None:
        e = self.index.get((x, y))
        if e is None:
            return None
        with open(self.path, "rb") as f:
            f.seek(e[0])
            return f.read(e[1])


def pack_kind(root: Path, kind: str, ext: str) -> list[int]:
    """Packs root/<kind>/<z>/<x>/<y>.<ext> into root/<kind>/<z>.vpk per level and
    removes the loose files; returns the levels packed."""
    base = root / kind
    levels = []
    if not base.is_dir():
        return levels
    for zdir in sorted((p for p in base.iterdir() if p.is_dir() and p.name.isdigit()), key=lambda p: int(p.name)):
        z = int(zdir.name)
        tiles: dict[tuple[int, int], Path] = {}
        for f in zdir.rglob(f"*.{ext}"):
            tiles[(int(f.parent.name), int(f.stem))] = f
        write_pack(base / f"{z}.vpk", z, tiles)
        shutil.rmtree(zdir)
        levels.append(z)
    return levels


def set_format(root: Path, version: int) -> None:
    """Rewrites the header line of theatre.vtx (and manifest.json's format)."""
    vtx = root / "theatre.vtx"
    lines = vtx.read_text(encoding="utf-8").splitlines()
    lines = [f"viper-theatre {version}" if ln.startswith("viper-theatre ") else ln for ln in lines]
    vtx.write_text("\n".join(lines) + "\n", encoding="utf-8")
    man = root / "manifest.json"
    if man.exists():
        text = man.read_text(encoding="utf-8")
        man.write_text(text.replace('"format": "viper-theatre 1"', f'"format": "viper-theatre {version}"'),
                       encoding="utf-8")


def write_checksums(root: Path) -> None:
    """SHA256SUMS over every file of the theatre (as the bake writes it)."""
    lines = []
    for p in sorted(root.rglob("*")):
        if p.is_file() and p.name != "SHA256SUMS":
            h = hashlib.sha256()
            with open(p, "rb") as f:
                for chunk in iter(lambda: f.read(1 << 20), b""):
                    h.update(chunk)
            lines.append(f"{h.hexdigest()}  {p.relative_to(root).as_posix()}")
    (root / "SHA256SUMS").write_text("\n".join(lines) + "\n", encoding="utf-8")
