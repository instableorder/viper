"""OpenStreetMap XML into the geometry the stress scene needs, streamed.

The extract is parsed with xml.etree.ElementTree.iterparse and each top-level
element is dropped as soon as it is handled, so memory is the node table (twelve
bytes a node inside the box) and the features, not the file. Stdlib only: this
reads `.osm` (and `.osm.gz`, `.osm.bz2`, `.osm.xz`) as BBBike or any other
"custom area" service produces it; nodes must come before ways and be sorted
by id, as every OSM extract writes them.

What is taken: buildings (closed ways with a `building` tag: footprint and
height), roads and waterways (ways, as ribbons), and the shapes that keep
trees out (road and waterway corridors, building pads, water, runways,
taxiways, aprons). Multipolygon relations are not read (a building or lake
that exists only as a relation is missed; the surface classes still keep trees
off the water).

OpenStreetMap data is (c) OpenStreetMap contributors, ODbL: what is derived
from it stays on the machine that made it.
"""
from __future__ import annotations

import bz2
import gzip
import lzma
import math
import re
import xml.etree.ElementTree as ET
from array import array
from bisect import bisect_left
from dataclasses import dataclass, field
from pathlib import Path
from typing import IO, Iterable

from geo import Projection

LEVEL_HEIGHT_M = 3.2
MIN_FOOTPRINT_M2 = 12.0
BUILDING_PAD_M = 3.0
ROAD_MARGIN_M = 2.0

HIGHWAY_WIDTH_M = {
    "motorway": 16.0, "motorway_link": 8.0, "trunk": 14.0, "trunk_link": 7.0, "primary": 12.0,
    "primary_link": 6.0, "secondary": 10.0, "secondary_link": 6.0, "tertiary": 9.0,
    "tertiary_link": 6.0, "residential": 7.0, "unclassified": 7.0, "living_street": 5.0,
    "service": 4.5,
}
WATERWAY_WIDTH_M = {"river": 20.0, "canal": 10.0, "stream": 3.0, "drain": 6.0, "ditch": 2.0}
AEROWAY_HALF_WIDTH_M = {"runway": 35.0, "taxiway": 18.0}
_HEIGHT = re.compile(r"^\s*(\d+(?:[.,]\d+)?)\s*(m|ft|')?\s*$")


def open_osm(path: Path) -> IO[bytes]:
    suffix = path.suffix.lower()
    opener = {".gz": gzip.open, ".bz2": bz2.open, ".xz": lzma.open}.get(suffix, open)
    return opener(path, "rb")


def parse_height(text: str | None) -> float | None:
    """Metres from a `height` tag ("12", "12.5 m", "40 ft", "40'"), None if unusable."""
    if text is None:
        return None
    m = _HEIGHT.match(text)
    if m is None:
        return None
    value = float(m.group(1).replace(",", "."))
    if m.group(2) in ("ft", "'"):
        value *= 0.3048
    return value if 0.5 <= value <= 1000.0 else None


class NodeStore:
    """Node positions in the scene's frame, by id, in a few bytes each."""

    def __init__(self) -> None:
        self.ids = array("q")
        self.east = array("f")
        self.north = array("f")

    def add(self, node_id: int, east: float, north: float) -> None:
        if self.ids and node_id <= self.ids[-1]:
            raise ValueError(f"node {node_id} is out of order: the extract must be sorted by id "
                             "(osmium sort), nodes before ways")
        self.ids.append(node_id)
        self.east.append(east)
        self.north.append(north)

    def get(self, node_id: int) -> tuple[float, float] | None:
        i = bisect_left(self.ids, node_id)
        if i < len(self.ids) and self.ids[i] == node_id:
            return self.east[i], self.north[i]
        return None

    def __len__(self) -> int:
        return len(self.ids)


@dataclass
class Footprint:
    east: float
    north: float
    height: float
    ring: list[tuple[float, float]]
    height_known: bool


@dataclass
class Linear:
    kind: str  # "road" or "waterway"
    width: float
    points: list[tuple[float, float]]


@dataclass
class Features:
    buildings: list[Footprint] = field(default_factory=list)
    roads: list[Linear] = field(default_factory=list)
    waterways: list[Linear] = field(default_factory=list)
    # Keep-out shapes for the scatter, in the scene's frame.
    keepout_lines: list[tuple[list[tuple[float, float]], float]] = field(default_factory=list)
    keepout_polygons: list[tuple[list[tuple[float, float]], float]] = field(default_factory=list)
    nodes_seen: int = 0
    nodes_kept: int = 0
    ways_seen: int = 0
    relations_ignored: int = 0
    buildings_skipped: int = 0  # not closed, partly outside the box, or too small


def signed_area(ring: list[tuple[float, float]]) -> float:
    a = 0.0
    for i, (x0, y0) in enumerate(ring):
        x1, y1 = ring[(i + 1) % len(ring)]
        a += x0 * y1 - x1 * y0
    return 0.5 * a


def building_height(tags: dict[str, str], default: float) -> tuple[float, bool]:
    h = parse_height(tags.get("height"))
    if h is not None:
        return h, True
    try:
        levels = float(tags.get("building:levels", ""))
    except ValueError:
        levels = 0.0
    if 0.0 < levels <= 200.0:
        return levels * LEVEL_HEIGHT_M, True
    return default, False


def _runs(points: Iterable[tuple[float, float] | None]) -> list[list[tuple[float, float]]]:
    """Pieces of a way with every node present, two points or more."""
    out: list[list[tuple[float, float]]] = []
    run: list[tuple[float, float]] = []
    for p in points:
        if p is None:
            if len(run) >= 2:
                out.append(run)
            run = []
        else:
            run.append(p)
    if len(run) >= 2:
        out.append(run)
    return out


def parse_osm(stream: IO[bytes], proj: Projection, box: tuple[float, float, float, float],
              default_height: float = 9.0, margin_m: float = 100.0) -> Features:
    """Read an OSM XML stream. `box` is (east0, north0, east1, north1) in the scene's frame;
    nodes further than `margin_m` outside it are dropped."""
    e0, n0, e1, n1 = box
    nodes = NodeStore()
    feats = Features()
    events = ET.iterparse(stream, events=("start", "end"))
    _, root = next(events)  # <osm>
    for event, elem in events:
        if event != "end":
            continue
        tag = elem.tag
        if tag == "node":
            feats.nodes_seen += 1
            east, north = proj.to_local(float(elem.get("lat")), float(elem.get("lon")))
            if e0 - margin_m <= east <= e1 + margin_m and n0 - margin_m <= north <= n1 + margin_m:
                nodes.add(int(elem.get("id")), east, north)
                feats.nodes_kept += 1
            root.clear()
        elif tag == "way":
            feats.ways_seen += 1
            _take_way(elem, nodes, feats, default_height)
            root.clear()
        elif tag == "relation":
            feats.relations_ignored += 1
            root.clear()
    return feats


def _take_way(elem: ET.Element, nodes: NodeStore, feats: Features, default_height: float) -> None:
    tags = {t.get("k"): t.get("v") for t in elem.iterfind("tag")}
    if not tags:
        return
    building = tags.get("building", "no") != "no" and "building" in tags
    highway = tags.get("highway")
    waterway = tags.get("waterway")
    aeroway = tags.get("aeroway")
    area_water = (tags.get("natural") == "water" or tags.get("landuse") in ("reservoir", "basin")
                  or waterway == "riverbank")
    if not (building or highway in HIGHWAY_WIDTH_M or waterway in WATERWAY_WIDTH_M or area_water
            or aeroway in ("runway", "taxiway", "apron")):
        return
    refs = [int(nd.get("ref")) for nd in elem.iterfind("nd")]
    pts = [nodes.get(r) for r in refs]
    closed = len(refs) >= 4 and refs[0] == refs[-1]

    if building or area_water or aeroway == "apron":
        if not closed or any(p is None for p in pts):
            feats.buildings_skipped += 1 if building else 0
            return
        ring = [p for p in pts[:-1] if p is not None]
        area = abs(signed_area(ring))
        if building:
            if area < MIN_FOOTPRINT_M2:
                feats.buildings_skipped += 1
                return
            xs = [p[0] for p in ring]
            ys = [p[1] for p in ring]
            cx, cy = 0.5 * (min(xs) + max(xs)), 0.5 * (min(ys) + max(ys))
            h, known = building_height(tags, default_height)
            feats.buildings.append(Footprint(cx, cy, h, [(x - cx, y - cy) for x, y in ring], known))
            feats.keepout_polygons.append((ring, BUILDING_PAD_M))
        else:
            feats.keepout_polygons.append((ring, 1.0))
        return

    if tags.get("tunnel") in ("yes", "culvert", "building_passage"):
        return
    for run in _runs(pts):
        if highway in HIGHWAY_WIDTH_M:
            width = HIGHWAY_WIDTH_M[highway]
            try:
                lanes = float(tags.get("lanes", ""))
                if 1.0 <= lanes <= 12.0:
                    width = max(width, lanes * 3.4)
            except ValueError:
                pass
            feats.roads.append(Linear("road", width, run))
            feats.keepout_lines.append((run, 0.5 * width + ROAD_MARGIN_M))
        elif waterway in WATERWAY_WIDTH_M:
            width = WATERWAY_WIDTH_M[waterway]
            feats.waterways.append(Linear("waterway", width, run))
            feats.keepout_lines.append((run, 0.5 * width + ROAD_MARGIN_M))
        elif aeroway in AEROWAY_HALF_WIDTH_M:
            feats.keepout_lines.append((run, AEROWAY_HALF_WIDTH_M[aeroway]))
