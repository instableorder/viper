#!/usr/bin/env python3
"""Convert a baked theatre from format 1 (loose tile files) to format 2 (one
pack file per level), in place:

    python tools/terrain/pack.py ~/.cache/viper/out/nevada

The tiles are not changed, only their container; the result reads the same in
the sim and the renderer. With --bc7 the imagery is also re-encoded from JPEG
to BC7 (GPU-ready, larger on disk; works on a format-2 theatre too).
Refreshes SHA256SUMS.
"""
from __future__ import annotations

import argparse
import os
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

from viper_terrain.pack import images_to_bc7, pack_kind, set_format, write_checksums  # noqa: E402


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("theatre", type=Path)
    ap.add_argument("--bc7", action="store_true", help="re-encode JPEG imagery as BC7")
    ap.add_argument("--jobs", type=int, default=max(1, (os.cpu_count() or 2) - 1))
    a = ap.parse_args()
    root = a.theatre
    vtx = (root / "theatre.vtx").read_text(encoding="utf-8").splitlines()
    fmt1 = vtx[0].strip() == "viper-theatre 1"
    bc7 = a.bc7 and not any(ln.split()[:2] == ["image_codec", "bc7"] for ln in vtx)
    if not fmt1 and not bc7:
        print(f"{root}: '{vtx[0]}', nothing to do")
        return 0
    t0 = time.time()
    if bc7:
        print(f"imagery as BC7: {images_to_bc7(root, a.jobs)} tiles")
    hz = pack_kind(root, "height", "vht")
    iz = pack_kind(root, "image", "vbc" if bc7 else "jpg")
    set_format(root, 2)
    write_checksums(root)
    print(f"packed height levels {hz} and image levels {iz} in {time.time() - t0:.0f} s")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
