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
unchanged, so packing is a pure container change. Imagery tiles are JPEG, or
BC7 (.vbc, bc7.py) where theatre.vtx says "image_codec bc7".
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
        if not tiles:
            continue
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


def _bc7_job(args):
    from .bc7 import encode_jpeg

    src, dst = args
    data = src.read_bytes() if isinstance(src, Path) else src
    dst.parent.mkdir(parents=True, exist_ok=True)
    dst.write_bytes(encode_jpeg(data))
    if isinstance(src, Path):
        src.unlink()
    return dst


def images_to_bc7(root: Path, jobs: int, log=print) -> int:
    """Re-encodes every JPEG imagery tile (loose or packed) as a BC7 tile
    (.vbc, see bc7.py), left loose for pack_kind(root, "image", "vbc"), and
    records "image_codec bc7" in theatre.vtx. Returns the tile count."""
    import multiprocessing as mp

    base = root / "image"
    work: list[tuple[Path | bytes, Path]] = []
    if base.is_dir():
        for f in sorted(base.rglob("*.jpg")):
            work.append((f, f.with_suffix(".vbc")))
        packs = sorted(base.glob("*.vpk"))
        for p in packs:
            pk = Pack(p)
            for (x, y) in sorted(pk.index):
                data = pk.read(x, y)
                if data[:4] == b"VBC7":
                    raise ValueError(f"{p}: already BC7")
                work.append((data, base / str(pk.z) / str(x) / f"{y}.vbc"))
        for p in packs:
            p.unlink()
    if work:
        ctx = mp.get_context("spawn")
        with ctx.Pool(max(1, jobs)) as pool:
            for i, _ in enumerate(pool.imap_unordered(_bc7_job, work, chunksize=8), 1):
                if i % 2000 == 0:
                    log(f"  BC7 {i}/{len(work)} tiles")
    if (root / "theatre.vtx").exists():  # the bake writes its index later
        set_index_line(root, "image_codec", "image_codec bc7")
    return len(work)


def set_index_line(root: Path, key: str, line: str) -> None:
    """Sets (or adds, after the header) one keyword line of theatre.vtx."""
    vtx = root / "theatre.vtx"
    lines = vtx.read_text(encoding="utf-8").splitlines()
    rest = [ln for ln in lines if ln.split()[:1] != [key]]
    rest.insert(1, line)
    vtx.write_text("\n".join(rest) + "\n", encoding="utf-8")
