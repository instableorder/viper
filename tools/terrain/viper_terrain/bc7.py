"""BC7 imagery tiles (.vbc, theatre format 2 with "image_codec bc7").

A tile is the GPU's own compressed format, so the renderer uploads it as it
is: no JPEG decode, a quarter of the memory of RGBA8 on the GPU. Layout,
little-endian:

    0   4  magic b"VBC7"
    4   4  u32 size of the largest mip in texels (256)
    8   4  u32 mip count (9: 256 down to 1)
    12  4  u32 size of the BC7 data after inflating
    16  ...   zlib stream: every mip's 4x4 blocks, 16 bytes each, row by row,
              largest mip first (mips under 4 x 4 take one block)

The mips are box-filtered in sRGB with the same rounding as the renderer's
build_mips(), then each is encoded on its own. Mips of 2 x 2 and 1 x 1
texels are padded to a block by repeating their edge.

Encoder: etcpak's BC7 (bc7enc by Rich Geldreich, MIT / public domain).
"""
from __future__ import annotations

import io
import struct
import zlib

import numpy as np

MAGIC = b"VBC7"
HEADER = struct.Struct("<4sIII")
SIZE = 256
MIPS = 9


def block_bytes(size: int = SIZE, mips: int = MIPS) -> int:
    n = 0
    s = size
    for _ in range(mips):
        b = max(1, (s + 3) // 4)
        n += b * b * 16
        s = max(1, s // 2)
    return n


def mip_chain(rgba: np.ndarray) -> list[np.ndarray]:
    """Box-filtered mips, (sum + 2) // 4 per channel, as the renderer does."""
    out = [rgba]
    m = rgba.astype(np.uint32)
    while m.shape[0] > 1:
        m = (m[0::2, 0::2] + m[1::2, 0::2] + m[0::2, 1::2] + m[1::2, 1::2] + 2) // 4
        out.append(m.astype(np.uint8))
    return out


def _encode_mip(m: np.ndarray) -> bytes:
    import etcpak

    if m.shape[0] < 4:
        reps = 4 // m.shape[0]
        m = np.repeat(np.repeat(m, reps, axis=0), reps, axis=1)
    m = np.ascontiguousarray(m)
    return etcpak.compress_bc7(m.tobytes(), m.shape[1], m.shape[0], etcpak.BC7CompressBlockParams())


def encode_rgb(rgb: np.ndarray) -> bytes:
    """A 256 x 256 RGB tile (uint8) as a .vbc blob."""
    if rgb.shape[:2] != (SIZE, SIZE):
        raise ValueError(f"imagery tile must be {SIZE} x {SIZE}, got {rgb.shape[:2]}")
    rgba = np.empty((SIZE, SIZE, 4), np.uint8)
    rgba[..., :3] = rgb[..., :3]
    rgba[..., 3] = 255
    data = b"".join(_encode_mip(m) for m in mip_chain(rgba))
    assert len(data) == block_bytes()
    return HEADER.pack(MAGIC, SIZE, MIPS, len(data)) + zlib.compress(data, 9)


def encode_jpeg(jpg: bytes) -> bytes:
    from PIL import Image

    with Image.open(io.BytesIO(jpg)) as im:
        return encode_rgb(np.asarray(im.convert("RGB")))


def decode_blocks(blob: bytes) -> bytes:
    """The BC7 blocks of a .vbc blob (checks the header and size)."""
    magic, size, mips, n = HEADER.unpack_from(blob)
    if magic != MAGIC or size != SIZE or mips != MIPS or n != block_bytes(size, mips):
        raise ValueError("not a 256 x 256 BC7 imagery tile")
    data = zlib.decompress(blob[HEADER.size:])
    if len(data) != n:
        raise ValueError("BC7 tile data has the wrong size")
    return data
