#!/usr/bin/env python3
"""Download the terrain detail materials listed in library.toml (CC0).

    python tools/materials/fetch.py            # into ~/.cache/viper/materials/src/<asset id>/

ambientCG publishes every asset under CC0 1.0 (public domain); each folder
gets a SOURCE.txt with the asset's page and licence. Already downloaded
assets are skipped. Then run build.py.
"""
from __future__ import annotations

import argparse
import io
import sys
import tomllib
import urllib.request
import zipfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
RESOLUTION = "2K-JPG"


def default_cache() -> Path:
    return Path.home() / ".cache" / "viper" / "materials" / "src"


def fetch_ambientcg(asset: str, dest: Path) -> None:
    url = f"https://ambientcg.com/get?file={asset}_{RESOLUTION}.zip"
    req = urllib.request.Request(url, headers={"User-Agent": "viper-materials/1"})
    with urllib.request.urlopen(req, timeout=120) as r:
        data = r.read()
    tmp = dest.with_name(dest.name + ".part")
    tmp.mkdir(parents=True, exist_ok=True)
    with zipfile.ZipFile(io.BytesIO(data)) as z:
        for name in z.namelist():
            if name.lower().endswith((".jpg", ".jpeg", ".png")):
                (tmp / Path(name).name).write_bytes(z.read(name))
    (tmp / "SOURCE.txt").write_text(
        f"ambientCG asset {asset} ({RESOLUTION})\nhttps://ambientcg.com/view?id={asset}\n"
        "Licence: CC0 1.0 Universal (public domain)\n")
    tmp.rename(dest)
    print(f"{asset}: {len(data) / 1048576:.1f} MB", flush=True)


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--library", type=Path, default=HERE / "library.toml")
    ap.add_argument("--out", type=Path, default=default_cache())
    a = ap.parse_args(argv)
    with a.library.open("rb") as f:
        lib = tomllib.load(f).get("material", [])
    for m in lib:
        site, asset = m["source"].split(":", 1)
        if site != "ambientcg":
            raise SystemExit(f"material {m['name']}: unknown source {site!r}")
        dest = a.out / asset
        if dest.is_dir():
            print(f"{asset}: already here")
            continue
        fetch_ambientcg(asset, dest)
    return 0


if __name__ == "__main__":
    sys.exit(main())
