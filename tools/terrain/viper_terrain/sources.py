"""Raw source data: listing, download cache and provenance records.

Every file the bake reads comes through here. Downloads land in the cache
directory (never in the repository) and are reused on the next run; each one
gets a provenance record (URL, size, SHA-256, server Last-Modified and ETag)
that goes into the theatre manifest, so a baked tile can be traced to the
exact input bytes. Delete a cache file to fetch it again.
"""
from __future__ import annotations

import hashlib
import json
import math
import os
import shutil
import sys
import threading
import time
import urllib.parse
import urllib.error
import urllib.request
import xml.etree.ElementTree as ET
from dataclasses import asdict, dataclass
from pathlib import Path

USER_AGENT = "viper-terrain-bake/1 (+https://github.com/instableorder/viper)"


@dataclass
class FileRecord:
    url: str
    path: str          # relative to the cache root
    size: int
    sha256: str
    last_modified: str
    etag: str


class Cache:
    def __init__(self, root: Path, offline: bool = False):
        self.root = root
        self.offline = offline
        self.root.mkdir(parents=True, exist_ok=True)
        self._records_path = root / "records.json"
        self.records: dict[str, FileRecord] = {}
        self._lock = threading.Lock()  # imagery fetches records from several threads
        if self._records_path.exists():
            for k, v in json.loads(self._records_path.read_text()).items():
                self.records[k] = FileRecord(**v)

    def save(self) -> None:
        with self._lock:
            tmp = self._records_path.with_suffix(".tmp")
            tmp.write_text(json.dumps({k: asdict(v) for k, v in sorted(self.records.items())}, indent=1))
            tmp.replace(self._records_path)

    def fetch(self, url: str, rel: str) -> FileRecord:
        """Download url to cache/rel once; return its provenance record."""
        dest = self.root / rel
        rec = self.records.get(rel)
        if rec and dest.exists() and dest.stat().st_size == rec.size:
            return rec
        if self.offline:
            raise FileNotFoundError(f"{rel} not in cache and --offline given")
        dest.parent.mkdir(parents=True, exist_ok=True)
        part = dest.with_suffix(dest.suffix + ".part")
        for attempt in range(5):
            try:
                req = urllib.request.Request(url, headers={"User-Agent": USER_AGENT})
                with urllib.request.urlopen(req, timeout=120) as r, open(part, "wb") as f:
                    lm = r.headers.get("Last-Modified", "")
                    etag = r.headers.get("ETag", "").strip('"')
                    shutil.copyfileobj(r, f, 1 << 20)
                break
            except OSError as e:  # network hiccup: back off and retry
                if isinstance(e, urllib.error.HTTPError) and 400 <= e.code < 500 and e.code != 429:
                    raise  # missing or refused: retrying will not help
                if attempt == 4:
                    raise
                print(f"  retry {url}: {e}", file=sys.stderr)
                time.sleep(2 ** attempt)
        h = hashlib.sha256()
        with open(part, "rb") as f:
            for chunk in iter(lambda: f.read(1 << 20), b""):
                h.update(chunk)
        part.replace(dest)
        rec = FileRecord(url, rel, dest.stat().st_size, h.hexdigest(), lm, etag)
        with self._lock:
            self.records[rel] = rec
        self.save()
        return rec

    def put(self, rel: str, url: str, data_path: Path, last_modified: str = "", etag: str = "") -> FileRecord:
        """Record a file the caller derived from url (for example an overview read)."""
        h = hashlib.sha256()
        with open(data_path, "rb") as f:
            for chunk in iter(lambda: f.read(1 << 20), b""):
                h.update(chunk)
        rec = FileRecord(url, rel, data_path.stat().st_size, h.hexdigest(), last_modified, etag)
        with self._lock:
            self.records[rel] = rec
        self.save()
        return rec

    def path(self, rec: FileRecord) -> Path:
        return self.root / rec.path


# --- USGS 3DEP on The National Map's public S3 bucket ------------------------

TNM = "https://prd-tnm.s3.amazonaws.com"


def s3_list(prefix: str) -> list[str]:
    return _s3_list(TNM, prefix)


def dem13_cells(south: float, north: float, west: float, east: float) -> list[tuple[int, int]]:
    """1x1 degree 3DEP cells (named by their north-west corner) covering a box."""
    cells = []
    for lat in range(math.floor(south) + 1, math.ceil(north) + 1):
        for lon in range(math.floor(west), math.ceil(east)):
            cells.append((lat, lon))
    return cells


def dem13_url(lat: int, lon: int) -> str:
    name = f"n{lat:02d}w{-lon:03d}"
    return f"{TNM}/StagedProducts/Elevation/13/TIFF/current/{name}/USGS_13_{name}.tif"


def dem1m_urls(project: str, tiles: list[str]) -> list[str]:
    return [f"{TNM}/StagedProducts/Elevation/1m/Projects/{project}/TIFF/USGS_1M_{t}_{project}.tif" for t in tiles]


# --- ESA WorldCover 10 m on AWS (CC BY 4.0) ---------------------------------

WORLDCOVER = "https://esa-worldcover.s3.eu-central-1.amazonaws.com"


def worldcover_urls(version: str, year: int, south: float, north: float, west: float, east: float) -> list[str]:
    out = []
    for lat in range(int(math.floor(south / 3) * 3), int(math.ceil(north / 3) * 3), 3):
        for lon in range(int(math.floor(west / 3) * 3), int(math.ceil(east / 3) * 3), 3):
            ns = f"N{lat:02d}" if lat >= 0 else f"S{-lat:02d}"
            ew = f"E{lon:03d}" if lon >= 0 else f"W{-lon:03d}"
            out.append(f"{WORLDCOVER}/{version}/{year}/map/ESA_WorldCover_10m_{year}_{version}_{ns}{ew}_Map.tif")
    return out


# --- NAIP on Microsoft Planetary Computer -----------------------------------

PC_STAC = "https://planetarycomputer.microsoft.com/api/stac/v1/search"
PC_TOKEN = "https://planetarycomputer.microsoft.com/api/sas/v1/token/naip"


def _post_json(url: str, body: dict) -> dict:
    req = urllib.request.Request(url, data=json.dumps(body).encode(),
                                 headers={"Content-Type": "application/json", "User-Agent": USER_AGENT})
    with urllib.request.urlopen(req, timeout=120) as r:
        return json.load(r)


def naip_items(bbox: list[float], years: list[str]) -> list[dict]:
    """STAC items (id, href, datetime, state, gsd, bbox, epsg) intersecting bbox."""
    items = []
    lo, hi = min(years), max(years)
    body = {"collections": ["naip"], "bbox": bbox, "limit": 1000, "datetime": f"{lo}-01-01/{hi}-12-31"}
    while True:
        d = _post_json(PC_STAC, body)
        for f in d["features"]:
            p = f["properties"]
            items.append({
                "id": f["id"],
                "href": f["assets"]["image"]["href"],
                "datetime": p["datetime"],
                "year": p["datetime"][:4],
                "state": p.get("naip:state", f["id"][:2]),
                "gsd": p.get("gsd"),
                "epsg": p.get("proj:epsg") or int(str(p.get("proj:code", "EPSG:0")).split(":")[-1]),
                "bbox": f["bbox"],
            })
        nxt = [l for l in d.get("links", []) if l.get("rel") == "next"]
        if not nxt:
            break
        body = nxt[0]["body"]
    items = [i for i in items if i["year"] in years]
    items.sort(key=lambda i: i["id"])
    return items


_token: tuple[float, str] | None = None
_token_lock = threading.Lock()


def naip_token(renew: bool = False) -> str:
    """Planetary Computer SAS token for NAIP, reused until 3 min before expiry.

    The endpoint hands out a shared token that may expire in minutes, so the
    returned msft:expiry is used rather than a fixed lifetime. renew=True drops
    the cached token (after a 403).
    """
    global _token
    from datetime import datetime
    with _token_lock:
        now = time.time()
        if renew or _token is None or now > _token[0]:
            with urllib.request.urlopen(urllib.request.Request(PC_TOKEN, headers={"User-Agent": USER_AGENT}),
                                        timeout=60) as r:
                d = json.load(r)
            exp = d.get("msft:expiry")
            until = datetime.fromisoformat(exp.replace("Z", "+00:00")).timestamp() if exp else now + 20 * 60
            _token = (max(now + 30, until - 180), d["token"])
        return _token[1]


# --- Sentinel-2 L2A on AWS (Copernicus data, free and open) -----------------

S2_COGS = "https://sentinel-cogs.s3.us-west-2.amazonaws.com"


def s2_scenes(tile: str, year: int, months: list[int]) -> list[dict]:
    """L2A scenes of one MGRS tile (e.g. '11SNB'): id, TCI href, cloud and nodata %."""
    zone, band, sq = tile[:2], tile[2], tile[3:]
    out = []
    for m in months:
        prefix = f"sentinel-s2-l2a-cogs/{int(zone)}/{band}/{sq}/{year}/{m}/"
        ids = sorted({k[len(prefix):].split("/")[0] for k in _s3_list(S2_COGS, prefix)})
        for sid in ids:
            url = f"{S2_COGS}/{prefix}{sid}/{sid}.json"
            with urllib.request.urlopen(urllib.request.Request(url, headers={"User-Agent": USER_AGENT}),
                                        timeout=60) as r:
                d = json.load(r)
            p = d["properties"]
            out.append({
                "id": sid,
                "tile": tile,
                "href": d["assets"]["visual"]["href"],
                "datetime": p["datetime"],
                "cloud": float(p.get("eo:cloud_cover", 100.0)),
                "nodata": float(p.get("s2:nodata_pixel_percentage", 100.0)),
                "epsg": int(p.get("proj:epsg") or str(p.get("proj:code", "EPSG:0")).split(":")[-1]),
                "bbox": d["bbox"],
            })
    out.sort(key=lambda s: s["id"])
    return out


def _s3_list(base: str, prefix: str) -> list[str]:
    keys: list[str] = []
    token = None
    ns = {"s3": "http://s3.amazonaws.com/doc/2006-03-01/"}
    while True:
        q = {"list-type": "2", "prefix": prefix}
        if token:
            q["continuation-token"] = token
        url = f"{base}/?{urllib.parse.urlencode(q)}"
        with urllib.request.urlopen(urllib.request.Request(url, headers={"User-Agent": USER_AGENT}), timeout=60) as r:
            root = ET.fromstring(r.read())
        keys += [e.text for e in root.findall("s3:Contents/s3:Key", ns)]
        nxt = root.find("s3:NextContinuationToken", ns)
        if nxt is None:
            return keys
        token = nxt.text
