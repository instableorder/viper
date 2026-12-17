#!/usr/bin/env python3
"""Build the terrain detail material set (terrain plan PR 7, DR-54).

Reads library.toml and each material's pictures (downloaded by fetch.py),
and writes one file the renderer loads at start (TerrainOptions::materials,
default <cache dir>/materials/terrain.vmt). Without the file the terrain
draws imagery only, as before.

    python tools/materials/build.py                    # from ~/.cache/viper/materials/src
    python tools/materials/build.py --synthetic        # procedural stand-ins, no download

File layout (.vmt), little-endian:

    0    4  magic b"VMT1"
    4    4  u32 material count N (at most 16)
    8    4  u32 size of the largest mip in texels (1024)
    12   4  u32 mip count (11: 1024 down to 1)
    16  16  u8 material per surface class (class order of materials.py), 255: none
    32   1  u8 the material steep ground turns into, 255: none
    33   3  zero
    36  N x 48  records: name (24 bytes, UTF-8, zero padded), f32 metres per
            repeat, f32 x 3 mean albedo (linear RGB), f32 mean height (0..1),
            f32 gloss (0 matte .. 1 mirror; files before 2026-12-17 have 0)
    then per material: albedo, BC7 (sRGB colour, alpha = height), every mip;
            normal, BC5 (x east, y north as in an OpenGL normal map), every
            mip. Mips under 4 x 4 take one block, like the imagery tiles.

Mips are box-filtered before encoding. Encoders: etcpak (BC7 by bc7enc, BC5;
MIT), as the imagery bake.
"""
from __future__ import annotations

import argparse
import struct
import sys
import tomllib
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "terrain"))
from viper_terrain import materials as classes  # noqa: E402

MAGIC = b"VMT1"
HEADER = struct.Struct("<4sIII16sB3x")
RECORD = struct.Struct("<24sffffff")
MAX_MATERIALS = 16
NONE = 255
# Ground coordinates wrap every PERIOD metres (VIPER_TERRAIN_DETAIL_PERIOD in
# engine/render/shaders/shared.h): a repeat must divide it.
PERIOD = 1200.0


def default_cache() -> Path:
    return Path.home() / ".cache" / "viper" / "materials"


def mip_count(size: int) -> int:
    return size.bit_length()


def block_bytes(size: int) -> int:
    n = 0
    s = size
    for _ in range(mip_count(size)):
        b = max(1, s // 4)
        n += b * b * 16
        s = max(1, s // 2)
    return n


def mips(img: np.ndarray) -> list[np.ndarray]:
    """Box-filtered chain, (sum + 2) // 4 per channel."""
    out = [img]
    m = img.astype(np.uint32)
    while m.shape[0] > 1:
        m = (m[0::2, 0::2] + m[1::2, 0::2] + m[0::2, 1::2] + m[1::2, 1::2] + 2) // 4
        out.append(m.astype(np.uint8))
    return out


def _pad(m: np.ndarray) -> np.ndarray:
    if m.shape[0] < 4:
        r = 4 // m.shape[0]
        m = np.repeat(np.repeat(m, r, axis=0), r, axis=1)
    return np.ascontiguousarray(m)


def encode_bc7(rgba: np.ndarray) -> bytes:
    import etcpak

    p = etcpak.BC7CompressBlockParams()
    return b"".join(etcpak.compress_bc7(_pad(m).tobytes(), max(4, m.shape[1]), max(4, m.shape[0]), p)
                    for m in mips(rgba))


def encode_bc5(rg: np.ndarray) -> bytes:
    import etcpak

    out = []
    for m in mips(rg):
        m = _pad(m)
        rgba = np.zeros((m.shape[0], m.shape[1], 4), np.uint8)
        rgba[..., :2] = m
        rgba[..., 3] = 255
        out.append(etcpak.compress_bc5(rgba.tobytes(), m.shape[1], m.shape[0]))
    return b"".join(out)


def srgb_to_linear(c: np.ndarray) -> np.ndarray:
    c = c.astype(np.float64) / 255.0
    return np.where(c <= 0.04045, c / 12.92, ((c + 0.055) / 1.055) ** 2.4)


# --- pictures -----------------------------------------------------------------------


def _find(folder: Path, *keys: str) -> Path | None:
    for key in keys:
        hits = sorted(p for p in folder.rglob("*") if p.suffix.lower() in (".jpg", ".jpeg", ".png")
                      and key.lower() in p.stem.lower())
        if hits:
            return hits[0]
    return None


def _load(path: Path, size: int, mode: str) -> np.ndarray:
    from PIL import Image

    with Image.open(path) as im:
        im = im.convert(mode)
        if im.size != (size, size):
            im = im.resize((size, size), Image.Resampling.LANCZOS)
        return np.asarray(im)


def from_sources(folder: Path, size: int) -> tuple[np.ndarray, np.ndarray]:
    """RGBA (alpha = height) and RG normal from a downloaded material folder."""
    colour = _find(folder, "_Color", "albedo", "diff")
    normal = _find(folder, "_NormalGL", "nor_gl", "normal")
    height = _find(folder, "_Displacement", "disp", "height")
    if colour is None or normal is None:
        raise SystemExit(f"{folder}: needs a colour and an OpenGL normal map")
    rgba = np.empty((size, size, 4), np.uint8)
    rgba[..., :3] = _load(colour, size, "RGB")
    if height is not None:
        h = _load(height, size, "L").astype(np.float64)
        lo, hi = np.percentile(h, [1, 99])
        rgba[..., 3] = np.clip((h - lo) / max(hi - lo, 1.0) * 255.0, 0, 255).astype(np.uint8)
    else:
        rgba[..., 3] = 128
    n = _load(normal, size, "RGB")
    return rgba, np.ascontiguousarray(n[..., :2])


# --- synthetic stand-ins ------------------------------------------------------------------


def _noise(rng: np.random.Generator, size: int, beta: float, lo_cut: float = 1.0) -> np.ndarray:
    """Tileable noise: white noise shaped to a 1/f^beta spectrum, 0..1."""
    f = np.fft.fftfreq(size) * size
    r = np.sqrt(f[None, :] ** 2 + f[:, None] ** 2)
    r[0, 0] = 1.0
    amp = r ** (-beta)
    amp[r < lo_cut] = 0.0
    spec = np.fft.fft2(rng.standard_normal((size, size))) * amp
    n = np.real(np.fft.ifft2(spec))
    n -= n.min()
    return n / max(n.max(), 1e-9)


# name: (dark sRGB, light sRGB, spectrum slope, relief, extra)
_SYNTH = {
    "gravel": ((118, 104, 88), (198, 184, 160), 0.9, 6.0, "stones"),
    "soil": ((120, 98, 74), (186, 160, 124), 1.3, 4.0, ""),
    "grass": ((86, 92, 50), (170, 160, 96), 0.7, 3.0, "streaks"),
    "forest": ((52, 44, 32), (120, 104, 72), 1.1, 5.0, "stones"),
    "snow": ((214, 218, 226), (250, 250, 252), 1.6, 2.0, ""),
    "asphalt": ((62, 62, 64), (120, 118, 116), 0.5, 1.5, ""),
    "concrete": ((150, 146, 140), (206, 202, 194), 0.8, 1.5, "joints"),
    "rock": ((96, 86, 78), (178, 166, 150), 1.5, 10.0, "cracks"),
}


def synthetic(name: str, size: int, seed: int) -> tuple[np.ndarray, np.ndarray]:
    dark, light, beta, relief, extra = _SYNTH.get(name, _SYNTH["gravel"])
    rng = np.random.default_rng(seed)
    h = 0.6 * _noise(rng, size, beta, 2.0) + 0.4 * _noise(rng, size, 0.6, 8.0)
    if extra == "stones":
        s = _noise(rng, size, 0.3, 24.0)
        h = 0.6 * h + 0.4 * np.clip((s - 0.55) * 4.0, 0.0, 1.0)
    elif extra == "streaks":
        s = _noise(rng, size, 0.5, 16.0)
        s = np.clip((s - 0.5) * 3.0 + 0.5, 0.0, 1.0)
        h = 0.5 * h + 0.5 * s
    elif extra == "joints":
        y, x = np.mgrid[0:size, 0:size]
        j = ((x % (size // 2)) < 3) | ((y % (size // 2)) < 3)
        h = np.where(j, h * 0.3, h)
    elif extra == "cracks":
        c = _noise(rng, size, 1.2, 4.0)
        h = 0.7 * h + 0.3 * (1.0 - np.abs(c - 0.5) * 2.0) ** 6
    h = (h - h.min()) / max(h.max() - h.min(), 1e-9)
    t = 0.55 * h + 0.45 * _noise(rng, size, 0.8, 4.0)
    col = np.array(dark, np.float64) + (np.array(light, np.float64) - dark) * t[..., None]
    rgba = np.empty((size, size, 4), np.uint8)
    rgba[..., :3] = np.clip(col, 0, 255).astype(np.uint8)
    rgba[..., 3] = (h * 255.0).astype(np.uint8)
    # Normal from the height's slope (wrapping, so it tiles); y north (OpenGL).
    hm = h * relief
    gx = (np.roll(hm, -1, axis=1) - np.roll(hm, 1, axis=1)) * 0.5
    gy = (np.roll(hm, -1, axis=0) - np.roll(hm, 1, axis=0)) * 0.5
    n = np.stack([-gx, gy, np.ones_like(gx)], axis=-1)
    n /= np.linalg.norm(n, axis=-1, keepdims=True)
    rg = np.clip((n[..., :2] * 0.5 + 0.5) * 255.0 + 0.5, 0, 255).astype(np.uint8)
    return rgba, np.ascontiguousarray(rg)


# --- file ---------------------------------------------------------------------------


def read_library(path: Path) -> list[dict]:
    with path.open("rb") as f:
        lib = tomllib.load(f).get("material", [])
    if not 1 <= len(lib) <= MAX_MATERIALS:
        raise SystemExit(f"{path}: 1 to {MAX_MATERIALS} materials, got {len(lib)}")
    for m in lib:
        k = PERIOD / float(m["repeat_m"])
        if abs(k - round(k)) > 1e-6:
            raise SystemExit(f"material {m['name']}: repeat_m must divide {PERIOD:g} m")
    return lib


def class_table(lib: list[dict]) -> tuple[bytes, int]:
    by_name = {v: k for k, v in classes.NAMES.items()}
    table = bytearray([NONE] * 16)
    slope = NONE
    for i, m in enumerate(lib):
        for c in m.get("classes", []):
            if c not in by_name:
                raise SystemExit(f"material {m['name']}: unknown surface class {c!r}")
            table[by_name[c]] = i
        if m.get("slope"):
            slope = i
    return bytes(table), slope


def write(out: Path, lib: list[dict], pictures: list[tuple[np.ndarray, np.ndarray]], size: int) -> None:
    table, slope = class_table(lib)
    parts = [HEADER.pack(MAGIC, len(lib), size, mip_count(size), table, slope)]
    for m, (rgba, _) in zip(lib, pictures):
        mean = srgb_to_linear(rgba[..., :3]).reshape(-1, 3).mean(axis=0)
        parts.append(RECORD.pack(m["name"].encode()[:23], float(m["repeat_m"]), *map(float, mean),
                                 float(rgba[..., 3].mean() / 255.0), float(m.get("gloss", 0.0))))
    for rgba, rg in pictures:
        a = encode_bc7(rgba)
        n = encode_bc5(rg)
        assert len(a) == len(n) == block_bytes(size), (len(a), len(n), block_bytes(size))
        parts += [a, n]
    out.parent.mkdir(parents=True, exist_ok=True)
    tmp = out.with_suffix(".tmp")
    tmp.write_bytes(b"".join(parts))
    tmp.replace(out)


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--library", type=Path, default=HERE / "library.toml")
    ap.add_argument("--sources", type=Path, default=default_cache() / "src",
                    help="downloaded materials, one folder per asset id (fetch.py)")
    ap.add_argument("--out", type=Path, default=default_cache() / "terrain.vmt")
    ap.add_argument("--size", type=int, default=1024, help="texels per side (power of two)")
    ap.add_argument("--synthetic", action="store_true", help="procedural stand-ins, no download")
    a = ap.parse_args(argv)
    if a.size < 4 or a.size & (a.size - 1):
        raise SystemExit("--size must be a power of two, at least 4")
    lib = read_library(a.library)
    pictures = []
    for i, m in enumerate(lib):
        if a.synthetic:
            pictures.append(synthetic(m["name"], a.size, 1000 + i))
        else:
            asset = m["source"].split(":", 1)[1]
            pictures.append(from_sources(a.sources / asset, a.size))
        print(f"{m['name']}: ok", flush=True)
    write(a.out, lib, pictures, a.size)
    print(f"wrote {a.out} ({a.out.stat().st_size / 1048576:.1f} MB, {len(lib)} materials)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
