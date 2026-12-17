#!/usr/bin/env python3
"""Convert a baked theatre from format 1 (loose tile files) to format 2 (one
pack file per level), in place:

    python tools/terrain/pack.py ~/.cache/viper/out/nevada

The tiles are not changed, only their container; the result reads the same in
the sim and the renderer. Refreshes SHA256SUMS.
"""
from __future__ import annotations

import argparse
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

from viper_terrain.pack import pack_kind, set_format, write_checksums  # noqa: E402


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("theatre", type=Path)
    a = ap.parse_args()
    root = a.theatre
    head = (root / "theatre.vtx").read_text(encoding="utf-8").splitlines()[0]
    if head.strip() != "viper-theatre 1":
        print(f"{root}: '{head}', nothing to do")
        return 0
    t0 = time.time()
    hz = pack_kind(root, "height", "vht")
    iz = pack_kind(root, "image", "jpg")
    set_format(root, 2)
    write_checksums(root)
    print(f"packed height levels {hz} and image levels {iz} in {time.time() - t0:.0f} s")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
