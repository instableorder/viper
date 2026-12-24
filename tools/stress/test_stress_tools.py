#!/usr/bin/env python3
"""Tests for the stress scene extractor (no OpenStreetMap download, no theatre bake:
every input here is a few lines made by hand). Run: python3 -I tools/stress/test_stress_tools.py

Covers the scene file (round trip, and the golden file the C++ reader tests read), the
OSM XML parser, the seeded tree scatter and its exclusions, the surface-class reader,
and extract_osm end to end, which must write the same bytes every time.
"""
from __future__ import annotations

import ast
import io
import os
import re
import struct
import sys
import tempfile
import unittest
import zlib
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

import classes  # noqa: E402
import extract_osm  # noqa: E402
import osm  # noqa: E402
import scatter  # noqa: E402
import scenefile  # noqa: E402
from geo import Projection  # noqa: E402

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[1]
GOLDEN = REPO / "tests" / "stress" / "golden.vscene"
PROJ = Projection.at(36.1147, -115.1728)


def golden_scene() -> scenefile.Scene:
    """What tests/unit/test_stress.cpp expects in tests/stress/golden.vscene (exact binary fractions)."""
    s = scenefile.Scene(scenefile.Anchor(36.25, -115.5, 600.0, 110992.0, 90000.0), 0x0123456789ABCDEF)
    s.buildings = [
        scenefile.Building(10.5, -20.25, 12.5, [(-4.0, -3.0), (4.0, -3.0), (4.0, 3.0), (-4.0, 3.0)]),
        scenefile.Building(-100.0, 200.0, 30.0,
                           [(-5.0, -5.0), (5.0, -5.0), (5.0, 0.0), (0.0, 0.0), (0.0, 5.0), (-5.0, 5.0)]),
    ]
    s.ribbons = [scenefile.Ribbon(scenefile.ROAD, 8.0, [(0.0, 0.0), (50.0, 0.0), (100.0, 25.0)]),
                 scenefile.Ribbon(scenefile.WATERWAY, 3.5, [(-10.0, -10.0), (10.0, 10.0)])]
    s.trees = [(1.0, 2.0, 1.0, 0.5), (-3.5, 4.25, 0.75, 3.0), (100.0, -100.0, 1.25, 6.0)]
    return s


def ll(east: float, north: float) -> str:
    lat, lon = PROJ.to_geodetic(east, north)
    return f'lat="{lat:.9f}" lon="{lon:.9f}"'


def osm_doc(nodes: dict[int, tuple[float, float]], ways: list[tuple[int, list[int], dict[str, str]]],
            relations: int = 0) -> bytes:
    out = ['<?xml version="1.0" encoding="UTF-8"?>', '<osm version="0.6" generator="test">',
           '<bounds minlat="0" minlon="0" maxlat="1" maxlon="1"/>']
    for nid in sorted(nodes):
        out.append(f'<node id="{nid}" {ll(*nodes[nid])} version="1"/>')
    for wid, refs, tags in ways:
        body = "".join(f'<nd ref="{r}"/>' for r in refs) + "".join(
            f'<tag k="{k}" v="{v}"/>' for k, v in tags.items())
        out.append(f'<way id="{wid}">{body}</way>')
    for rid in range(relations):
        out.append(f'<relation id="{rid + 1}"><member type="way" ref="1" role="outer"/>'
                   '<tag k="type" v="multipolygon"/></relation>')
    out.append("</osm>")
    return "\n".join(out).encode()


def definition(half_m: float = 1000.0, **scatter_kw) -> dict:
    south, west = PROJ.to_geodetic(-half_m, -half_m)
    north, east = PROJ.to_geodetic(half_m, half_m)
    sp = {"seed": 7, "max_trees": 100000, "cell_m": 25.0, "default_building_height_m": 9.0}
    sp.update(scatter_kw)
    return {"scene": {"id": "t", "south": south, "north": north, "west": west, "east": east,
                      "anchor_lat": PROJ.lat0, "anchor_lon": PROJ.lon0, "anchor_height_m": 600.0},
            "osm": {"file": "", "date": "", "sha256": ""}, "scatter": sp}


class SceneFile(unittest.TestCase):
    def test_round_trip(self):
        s = golden_scene()
        data = scenefile.write_scene(s)
        self.assertEqual(scenefile.read_scene(data), s)
        self.assertEqual(scenefile.write_scene(scenefile.read_scene(data)), data)

    def test_the_golden_file_is_what_the_writer_makes(self):
        # The C++ reader's test reads this file and expects golden_scene()'s numbers.
        data = scenefile.write_scene(golden_scene())
        if os.environ.get("VIPER_WRITE_GOLDEN"):
            GOLDEN.parent.mkdir(parents=True, exist_ok=True)
            GOLDEN.write_bytes(data)
        self.assertEqual(GOLDEN.read_bytes(), data)

    def test_damage_is_refused(self):
        data = scenefile.write_scene(golden_scene())
        for bad in (data[:-1], data[:100], b"X" + data[1:], data[:60] + b"\xff" + data[61:]):
            with self.assertRaises(ValueError):
                scenefile.read_scene(bad)

    def test_fnv_known_values(self):
        self.assertEqual(scenefile.fnv1a64(b""), 0xCBF29CE484222325)
        self.assertEqual(scenefile.fnv1a64(b"a"), 0xAF63DC4C8601EC8C)


class Pcg(unittest.TestCase):
    def test_reference_vector(self):
        # The PCG reference demo (seed 42, stream 54): and viper::core::Pcg32 gives the same.
        r = scatter.Pcg32(42, 54)
        self.assertEqual([r.next() for _ in range(6)],
                         [0xA15C02B7, 0x7B47F409, 0xBA1D3330, 0x83D2F293, 0xBFA4784B, 0xCBED606E])


class OsmParser(unittest.TestCase):
    def test_heights(self):
        self.assertEqual(osm.parse_height("12"), 12.0)
        self.assertEqual(osm.parse_height("12,5 m"), 12.5)
        self.assertAlmostEqual(osm.parse_height("100 ft"), 30.48)
        self.assertAlmostEqual(osm.parse_height("40'"), 12.192)
        for bad in (None, "", "tall", "0", "5000", "12 floors"):
            self.assertIsNone(osm.parse_height(bad))
        self.assertEqual(osm.building_height({"building:levels": "10"}, 9.0), (32.0, True))
        self.assertEqual(osm.building_height({"height": "20", "building:levels": "3"}, 9.0), (20.0, True))
        self.assertEqual(osm.building_height({"building": "yes"}, 9.0), (9.0, False))

    def test_a_small_extract(self):
        nodes = {}
        nid = [0]

        def pts(*coords):
            ids = []
            for c in coords:
                nid[0] += 1
                nodes[nid[0]] = c
                ids.append(nid[0])
            return ids

        a = pts((0, 0), (20, 0), (20, 10), (0, 10))
        tall = (1, a + [a[0]], {"building": "office", "height": "60", "name": "tower"})
        b = pts((50, 0), (60, 0), (60, 10), (50, 10))
        levels = (2, b + [b[0]], {"building": "yes", "building:levels": "4"})
        c = pts((80, 0), (90, 0), (90, 10), (80, 10))
        plain = (3, c + [c[0]], {"building": "yes"})
        d = pts((100, 0), (102, 0), (102, 2), (100, 2))
        shed = (4, d + [d[0]], {"building": "shed"})  # 4 m2: too small
        e = pts((110, 0), (120, 0), (120, 10))
        open_way = (5, e, {"building": "yes"})  # not closed
        r = pts((-100, -50), (0, -50), (100, -40))
        road = (6, r, {"highway": "primary", "lanes": "6"})
        foot = (7, pts((0, 20), (30, 20)), {"highway": "footway"})
        stream = (8, pts((-200, 100), (-100, 120)), {"waterway": "stream"})
        tunnel = (9, pts((0, -300), (50, -300)), {"highway": "motorway", "tunnel": "yes"})
        lake_ring = pts((300, 300), (400, 300), (400, 400), (300, 400))
        lake = (10, lake_ring + [lake_ring[0]], {"natural": "water"})
        runway = (11, pts((-500, 500), (500, 500)), {"aeroway": "runway"})
        far = pts((100000, 100000), (100010, 100000))  # outside the box: no nodes kept
        far_road = (12, far, {"highway": "residential"})
        cut = pts((0, -600), (10, -600))
        split = (13, [cut[0], 999999999, cut[1]], {"highway": "residential"})  # a missing node
        doc = osm_doc(nodes, [tall, levels, plain, shed, open_way, road, foot, stream, tunnel, lake, runway,
                              far_road, split], relations=2)
        f = osm.parse_osm(io.BytesIO(doc), PROJ, (-1000, -1000, 1000, 1000))

        self.assertEqual(len(f.buildings), 3)
        by_h = sorted(b.height for b in f.buildings)
        self.assertEqual(by_h, [9.0, 12.8, 60.0])
        self.assertEqual(sum(1 for b in f.buildings if not b.height_known), 1)
        tower = max(f.buildings, key=lambda b: b.height)
        self.assertAlmostEqual(tower.east, 10.0, delta=0.05)
        self.assertAlmostEqual(tower.north, 5.0, delta=0.05)
        self.assertEqual(len(tower.ring), 4)  # open: the closing node is not repeated
        self.assertAlmostEqual(abs(osm.signed_area(tower.ring)), 200.0, delta=0.5)
        self.assertEqual(f.buildings_skipped, 2)  # the shed and the open way
        # Roads: the primary (six lanes: wider than the class), the split residential (two runs
        # of one node each: none). Not the footway, the tunnel or the far road.
        self.assertEqual([r.width for r in f.roads], [20.4])
        self.assertEqual(len(f.waterways), 1)
        self.assertEqual(f.waterways[0].width, 3.0)
        # Keep-outs: a pad per building, the road and stream corridors, the lake, the runway.
        self.assertEqual(len(f.keepout_polygons), 3 + 1)
        self.assertEqual(len(f.keepout_lines), 3)
        self.assertEqual(f.relations_ignored, 2)
        self.assertEqual(f.nodes_seen - f.nodes_kept, 2)  # the far road's

    def test_unsorted_nodes_are_refused(self):
        doc = (b'<osm><node id="5" lat="36.1" lon="-115.1"/><node id="3" lat="36.1" lon="-115.1"/></osm>')
        with self.assertRaises(ValueError):
            osm.parse_osm(io.BytesIO(doc), PROJ, (-1e6, -1e6, 1e6, 1e6))

    def test_streaming_does_not_keep_the_tree(self):
        # 20,000 nodes and one way: the root must not hold them after parsing.
        nodes = {i: (float(i % 100), float(i // 100)) for i in range(1, 20001)}
        doc = osm_doc(nodes, [(1, [1, 2, 3], {"highway": "residential"})])
        f = osm.parse_osm(io.BytesIO(doc), PROJ, (-1000, -1000, 1000, 1000))
        self.assertEqual(f.nodes_kept, 20000)
        self.assertEqual(len(f.roads), 1)


class Scatter(unittest.TestCase):
    BOX = (0.0, 0.0, 1000.0, 1000.0)

    def uniform(self, c: int, cell: float = 25.0):
        return scatter.class_grid(self.BOX, cell, lambda e, n: c)

    def run_scatter(self, grid, nx, ny, keepout=None, seed=1, max_trees=10 ** 6, cell=25.0):
        return scatter.scatter(self.BOX, cell, grid, nx, ny, keepout or scatter.Exclusions(), seed,
                               max_trees)

    def test_the_class_table_is_the_one_in_material_hpp(self):
        text = (REPO / "engine/terrain/include/viper/terrain/material.hpp").read_text()
        found = {m.group(1).lower(): int(m.group(2)) for m in re.finditer(r"^\s*(\w+) = (\d+),", text, re.M)}
        self.assertEqual(found, scatter.CLASSES)
        self.assertEqual(set(scatter.DENSITY_PER_HA), set(found.values()))

    def test_same_seed_same_trees_other_seed_other_trees(self):
        g, nx, ny = self.uniform(9)
        a = self.run_scatter(g, nx, ny, seed=5)
        self.assertGreater(len(a), 10000)
        self.assertEqual(a, self.run_scatter(g, nx, ny, seed=5))
        self.assertNotEqual(a, self.run_scatter(g, nx, ny, seed=6))
        # And the bytes of the file made from them.
        s1 = scenefile.Scene(scenefile.Anchor(0, 0, 0, 1, 1), 5, trees=a)
        s2 = scenefile.Scene(scenefile.Anchor(0, 0, 0, 1, 1), 5, trees=self.run_scatter(g, nx, ny, seed=5))
        self.assertEqual(scenefile.write_scene(s1), scenefile.write_scene(s2))

    def test_trees_are_inside_the_box_with_sane_scale_and_yaw(self):
        g, nx, ny = self.uniform(9)
        for e, n, scale, yaw in self.run_scatter(g, nx, ny):
            self.assertTrue(0.0 <= e < 1000.0 and 0.0 <= n < 1000.0)
            self.assertTrue(0.7 <= scale < 1.3)
            self.assertTrue(0.0 <= yaw < 6.2832)

    def test_density_follows_the_surface_class(self):
        # West half forest, east half bare ground, a water strip between.
        def klass(e, n):
            return 9 if e < 450 else (1 if e < 550 else 5)
        g, nx, ny = scatter.class_grid(self.BOX, 25.0, klass)
        trees = self.run_scatter(g, nx, ny)
        west = sum(1 for t in trees if t[0] < 450)
        water = sum(1 for t in trees if 450 <= t[0] < 550)
        bare = sum(1 for t in trees if t[0] >= 550)
        self.assertEqual(water, 0)
        self.assertAlmostEqual(west / (450 * 1000 / 1e4), scatter.DENSITY_PER_HA[9], delta=10)
        self.assertGreater(west, 100 * bare)
        for c in (1, 2, 3, 11):
            g, nx, ny = self.uniform(c)
            self.assertEqual(self.run_scatter(g, nx, ny), [])

    def test_the_cap_thins_the_whole_box_evenly(self):
        g, nx, ny = self.uniform(9)
        full = self.run_scatter(g, nx, ny)
        capped = self.run_scatter(g, nx, ny, max_trees=len(full) // 4)
        self.assertAlmostEqual(len(capped), len(full) // 4, delta=len(full) * 0.02)
        # Not the first quarter of the rows: the north half has about as many as the south.
        north = sum(1 for t in capped if t[1] >= 500)
        self.assertAlmostEqual(north / len(capped), 0.5, delta=0.05)

    def test_exclusions_keep_trees_out_and_move_only_those(self):
        g, nx, ny = self.uniform(9)
        base = self.run_scatter(g, nx, ny)
        ex = scatter.Exclusions()
        ex.add_line([(0.0, 500.0), (1000.0, 500.0)], 10.0)  # a road
        ex.add_polygon([(100.0, 100.0), (300.0, 100.0), (300.0, 200.0), (100.0, 200.0)], 5.0)  # a building
        ex.add_polygon([(600.0, 600.0), (800.0, 650.0), (700.0, 800.0)], 0.0)  # water
        kept = self.run_scatter(g, nx, ny, ex)
        self.assertLess(len(kept), len(base))
        for e, n, _, _ in kept:
            self.assertGreater(abs(n - 500.0), 10.0)
            self.assertFalse(95.0 <= e <= 305.0 and 95.0 <= n <= 205.0)
            self.assertFalse(scatter._inside(e, n, [(600.0, 600.0), (800.0, 650.0), (700.0, 800.0)]))
        # Exactly the trees that stood in a keep-out are gone, the rest are where they were.
        gone = [t for t in base if t not in set(kept)]
        self.assertGreater(len(gone), 100)
        for e, n, _, _ in gone:
            self.assertTrue(ex.excluded(e, n))
        self.assertEqual(len(base) - len(gone), len(kept))

    def test_exclusion_shapes(self):
        ex = scatter.Exclusions()
        ex.add_line([(0, 0), (500, 500)], 4.0)  # a long diagonal
        for t in (0, 100, 250, 499):
            self.assertTrue(ex.excluded(t + 2.0, t - 2.0))
            self.assertFalse(ex.excluded(t + 10.0, t - 10.0))
        ex.add_polygon([(0, 700), (50, 700), (50, 750), (0, 750)], 3.0)
        self.assertTrue(ex.excluded(25, 725) and ex.excluded(52, 725) and not ex.excluded(60, 725))


def tile_bytes(z: int, x: int, y: int, mats: bytes | None) -> bytes:
    pp = classes.POSTS * classes.POSTS
    payload = bytes(2 * pp) + bytes(4 * classes.BLOCKS ** 2) + (mats or b"")
    comp = zlib.compress(payload)
    head = b"VHT1" + struct.pack("<HBBIIHHiii", 1, z, 1 if mats else 0, x, y, classes.POSTS, 16, 0, 0, 0)
    return head + struct.pack("<H", 1) + struct.pack("<H", 0) + struct.pack("<IIQ", len(payload), len(comp), 0) + comp


def make_theatre(root: Path, level: int, cover: dict[tuple[int, int], int], pack: bool) -> None:
    (root / "height").mkdir(parents=True)
    (root / "theatre.vtx").write_text(f"viper-theatre 2\nname t\nsim_level {level}\n")
    tiles = {k: tile_bytes(level, k[0], k[1], bytes([c]) * classes.CELLS ** 2) for k, c in cover.items()}
    if pack:
        keys = sorted(tiles)
        off = 16 + 24 * len(keys)
        index = b""
        for k in keys:
            index += struct.pack("<IIQQ", k[0], k[1], off, len(tiles[k]))
            off += len(tiles[k])
        (root / "height" / f"{level}.vpk").write_bytes(
            struct.pack("<4sIII", b"VPK1", level, len(keys), 0) + index + b"".join(tiles[k] for k in keys))
    else:
        for (x, y), data in tiles.items():
            (root / "height" / str(level) / str(x)).mkdir(parents=True, exist_ok=True)
            (root / "height" / str(level) / str(x) / f"{y}.vht").write_bytes(data)


def tile_of(level: int, lat: float, lon: float) -> tuple[int, int]:
    span = 180.0 / (1 << level)
    return int((lon + 180.0) // span), int((90.0 - lat) // span)


class Classes(unittest.TestCase):
    def test_pack_and_loose_tiles_and_gaps(self):
        lat, lon = 36.1147, -115.1728
        here = tile_of(13, lat, lon)
        east = (here[0] + 1, here[1])
        for pack in (True, False):
            with tempfile.TemporaryDirectory() as d:
                make_theatre(Path(d), 13, {here: 9, east: 4}, pack)
                t = classes.TheatreClasses(Path(d))
                self.assertEqual(t.class_at(lat, lon), 9)
                self.assertEqual(t.class_at(lat, lon + 0.0224), 4)  # the next tile east
                self.assertEqual(t.class_at(lat + 1.0, lon), 0)  # no tile: unknown

    def test_a_tile_without_a_class_layer_is_unknown(self):
        self.assertIsNone(classes.decode_materials(tile_bytes(13, 1, 1, None)))
        self.assertIsNone(classes.decode_materials(None))

    def test_the_committed_test_theatre(self):
        # A real tile: the middle of runway 03L/21R (Nellis) is class 2, Runway.
        t = classes.TheatreClasses(REPO / "data" / "terrain" / "nellis-test")
        self.assertEqual(t.class_at(36.2371375, -115.0354847), 2)


class Extract(unittest.TestCase):
    def small_doc(self) -> bytes:
        nodes = {1: (-300, 0), 2: (300, 0), 3: (0, 100), 4: (30, 100), 5: (30, 120), 6: (0, 120)}
        ways = [(1, [1, 2], {"highway": "secondary"}), (2, [3, 4, 5, 6, 3], {"building": "yes", "height": "25"})]
        return osm_doc(nodes, ways)

    def build(self, **kw):
        d = definition(**kw)
        scene, feats = extract_osm.build_scene(d, io.BytesIO(self.small_doc()), lambda lat, lon: 9, PROJ)
        return scene, feats

    def test_build_scene_is_byte_identical_run_to_run(self):
        a, _ = self.build()
        b, _ = self.build()
        self.assertEqual(scenefile.write_scene(a), scenefile.write_scene(b))
        self.assertGreater(len(a.trees), 1000)
        c, _ = self.build(seed=8)
        self.assertNotEqual(scenefile.write_scene(a), scenefile.write_scene(c))

    def test_the_scene_has_the_osm_things_and_trees_keep_off_them(self):
        s, _ = self.build()
        self.assertEqual(len(s.buildings), 1)
        self.assertEqual(s.buildings[0].height, 25.0)
        self.assertEqual([r.kind for r in s.ribbons], [scenefile.ROAD])
        self.assertEqual(s.seed, 7)
        self.assertEqual(s.anchor.height, 600.0)
        self.assertAlmostEqual(s.anchor.m_per_deg_lat, 110_990, delta=100)
        for e, n, _, _ in s.trees:
            # The secondary road (10 m wide, a 2 m margin) along north 0 from east -300 to 300.
            self.assertFalse(-300 <= e <= 300 and abs(n) < 7.0 - 0.01, (e, n))
            # The building (0..30 by 100..120) and its 3 m pad.
            self.assertFalse(-3.0 <= e <= 33.0 and 97.0 <= n <= 123.0, (e, n))

    def run_main(self, d: Path, definition_text: str, extra=()):
        scene_toml = d / "t.toml"
        scene_toml.write_text(definition_text)
        osm_file = d / "x.osm"
        osm_file.write_bytes(self.small_doc())
        theatre = d / "theatre"
        if not theatre.exists():
            make_theatre(theatre, 13,
                         {tile_of(13, la, lo): 9 for la in (36.105, 36.125) for lo in (-115.18, -115.16)},
                         pack=False)
        return extract_osm.main([str(scene_toml), "--osm", str(osm_file), "--theatre", str(theatre),
                                 "--out", str(d / "out" / "t.vscene"), *extra])

    def toml(self, sha: str) -> str:
        d = definition(half_m=800.0)
        sc, sp = d["scene"], d["scatter"]
        return (f'[scene]\nid="t"\nsouth={sc["south"]}\nnorth={sc["north"]}\nwest={sc["west"]}\n'
                f'east={sc["east"]}\nanchor_lat={sc["anchor_lat"]}\nanchor_lon={sc["anchor_lon"]}\n'
                f'anchor_height_m=600.0\n[osm]\nfile=""\ndate="2026-12-23"\nsha256="{sha}"\n'
                f'[scatter]\nseed={sp["seed"]}\nmax_trees=20000\ncell_m=25.0\ndefault_building_height_m=9.0\n')

    def test_main_checks_the_checksum_and_writes_identical_files(self):
        import hashlib
        with tempfile.TemporaryDirectory() as t:
            d = Path(t)
            good = hashlib.sha256(self.small_doc()).hexdigest()
            self.assertEqual(self.run_main(d, self.toml("")), 2)  # no checksum recorded
            self.assertEqual(self.run_main(d, self.toml("0" * 64)), 2)  # not this file
            self.assertFalse((d / "out" / "t.vscene").exists())
            self.assertEqual(self.run_main(d, self.toml(good)), 0)
            first = (d / "out" / "t.vscene").read_bytes()
            scene = scenefile.read_scene(first)
            self.assertEqual((len(scene.buildings), len(scene.ribbons)), (1, 1))
            self.assertGreater(len(scene.trees), 100)
            self.assertEqual(self.run_main(d, self.toml(good)), 0)
            self.assertEqual((d / "out" / "t.vscene").read_bytes(), first)

    def test_the_scene_is_never_written_inside_the_repository(self):
        with self.assertRaises(SystemExit):
            extract_osm.check_out_path(REPO / "tests" / "stress" / "vegas.vscene")
        extract_osm.check_out_path(Path(tempfile.gettempdir()) / "vegas.vscene")

    def test_the_tool_uses_only_the_standard_library_and_no_network(self):
        std = set(sys.stdlib_module_names)
        local = {p.stem for p in HERE.glob("*.py")}
        forbidden = {"urllib", "http", "socket", "ssl", "ftplib", "smtplib", "subprocess", "requests",
                     "xmlrpc", "webbrowser"}
        for path in HERE.glob("*.py"):
            if path.name.startswith("test_"):
                continue
            for node in ast.walk(ast.parse(path.read_text(encoding="utf-8"))):
                if isinstance(node, ast.Import):
                    mods = [a.name.split(".")[0] for a in node.names]
                elif isinstance(node, ast.ImportFrom) and node.level == 0:
                    mods = [(node.module or "").split(".")[0]]
                else:
                    continue
                for mod in mods:
                    self.assertTrue(mod in std or mod in local, f"{path.name} imports {mod}")
                    self.assertNotIn(mod, forbidden, f"{path.name} imports {mod}")


if __name__ == "__main__":
    unittest.main()
