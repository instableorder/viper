#!/usr/bin/env python3
"""Check a baked theatre: checksums, tile decoding, provenance.

    python tools/terrain/check_theatre.py data/terrain/nellis-test

Fails if a file differs from SHA256SUMS, a height tile does not decode or
names a source missing from the index, or the manifest lacks a licence for a
source. Needs numpy only.
"""
from __future__ import annotations

import hashlib
import json
import sys
import zlib
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from viper_terrain.tilefile import decode  # noqa: E402
from viper_terrain.pack import Pack  # noqa: E402
from viper_terrain import backdrop  # noqa: E402
from viper_terrain.bc7 import decode_blocks  # noqa: E402


def main() -> int:
    root = Path(sys.argv[1])
    problems = []
    sums = {}
    for line in (root / "SHA256SUMS").read_text().splitlines():
        digest, rel = line.split("  ", 1)
        sums[rel] = digest
    files = sorted(p.relative_to(root).as_posix() for p in root.rglob("*") if p.is_file())
    for rel in files:
        if rel == "SHA256SUMS":
            continue
        if rel not in sums:
            problems.append(f"{rel}: not in SHA256SUMS")
        elif hashlib.sha256((root / rel).read_bytes()).hexdigest() != sums[rel]:
            problems.append(f"{rel}: checksum mismatch")
    for rel in sums:
        if rel not in files:
            problems.append(f"{rel}: listed in SHA256SUMS but missing")
    ids = set()
    for line in (root / "theatre.vtx").read_text().splitlines():
        w = line.split()
        if w and w[0] == "source":
            ids.add(int(w[1]))
    manifest = json.loads((root / "manifest.json").read_text())
    for s in manifest["sources"]:
        if not s.get("licence") or not s.get("url"):
            problems.append(f"source {s['id']}: no licence or URL in manifest")
    used = set()
    tiles: list[tuple[str, tuple[int, int, int], bytes]] = []
    for p in sorted((root / "height").rglob("*.vht")):
        z, x, y = p.relative_to(root / "height").with_suffix("").parts
        tiles.append((p.relative_to(root).as_posix(), (int(z), int(x), int(y)), p.read_bytes()))
    for p in sorted((root / "height").glob("*.vpk")):
        try:
            pack = Pack(p)
        except ValueError as e:
            problems.append(f"{p.relative_to(root)}: {e}")
            continue
        if str(pack.z) != p.stem:
            problems.append(f"{p.relative_to(root)}: pack level {pack.z} does not match its name")
        for x, y in sorted(pack.index):
            tiles.append((f"{p.relative_to(root).as_posix()}[{x},{y}]", (pack.z, x, y), pack.read(x, y)))
    for name, zxy, data in tiles:
        try:
            t = decode(data)
        except ValueError as e:
            problems.append(f"{name}: {e}")
            continue
        if (t.key.z, t.key.x, t.key.y) != zxy:
            problems.append(f"{name}: header key {t.key} does not match its place")
        if not t.sources:
            problems.append(f"{name}: no sources recorded")
        used.update(t.sources)
    # BC7 imagery tiles must inflate to the right size (JPEGs are not decoded).
    bc7 = any(ln.split()[:2] == ["image_codec", "bc7"]
              for ln in (root / "theatre.vtx").read_text().splitlines())
    images = 0
    if bc7:
        for p in sorted((root / "image").glob("*.vpk")):
            pack = Pack(p)
            for x, y in sorted(pack.index):
                images += 1
                try:
                    decode_blocks(pack.read(x, y))
                except (ValueError, zlib.error) as e:
                    problems.append(f"{p.relative_to(root)}[{x},{y}]: {e}")
    # The backdrop grid (optional) must inflate; its source is the GLO-90 one.
    for ln in (root / "theatre.vtx").read_text().splitlines():
        w = ln.split()
        if w[:1] == ["backdrop"]:
            try:
                backdrop.read(root / w[1])
            except (ValueError, OSError, zlib.error) as e:
                problems.append(f"{w[1]}: {e}")
            used.add(7)
    missing = used - ids
    if missing:
        problems.append(f"tiles name sources {sorted(missing)} that the index lacks")
    for sid in used:
        s = next((s for s in manifest["sources"] if s["id"] == sid), None)
        if s is None or not s["files"]:
            problems.append(f"source {sid} is used by tiles but has no input files in manifest.json")
    if problems:
        print(f"FAIL: {root}")
        for m in problems:
            print(f"  {m}")
        return 1
    extra = f", {images} BC7 imagery tiles" if bc7 else ""
    print(f"PASS: {root}: {len(files)} files, {len(tiles)} height tiles{extra}, sources {sorted(used)}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
