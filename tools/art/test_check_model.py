#!/usr/bin/env python3
"""Tests for check_model.py: builds small GLB files in memory and checks that
the validator accepts a good model and reports each kind of mistake.

Run: python3 tools/art/test_check_model.py
"""

import json
import struct
import sys
import tempfile
import unittest
import zlib
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import check_model as cm  # noqa: E402


def png(w, h):
    def chunk(t, d):
        c = struct.pack(">I", len(d)) + t + d
        return c + struct.pack(">I", zlib.crc32(t + d) & 0xFFFFFFFF)
    raw = b"".join(b"\x00" + b"\x80" * (w * 3) for _ in range(h))
    return (b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", struct.pack(">IIBBBBB", w, h, 8, 2, 0, 0, 0))
            + chunk(b"IDAT", zlib.compress(raw)) + chunk(b"IEND", b""))


class Builder:
    """Collects nodes, boxes, materials and images into one GLB."""

    def __init__(self):
        self.nodes, self.meshes, self.accessors, self.views = [], [], [], []
        self.materials, self.images, self.textures, self.animations = [], [], [], []
        self.blob = bytearray()
        self.roots = []
        self.extra = {}

    def _view(self, data):
        while len(self.blob) % 4:
            self.blob.append(0)
        self.views.append({"buffer": 0, "byteOffset": len(self.blob), "byteLength": len(data)})
        self.blob += data
        return len(self.views) - 1

    def material(self, name, **kw):
        m = {"name": name, "pbrMetallicRoughness": {
            "baseColorFactor": [0.2, 0.2, 0.2, 1], "metallicFactor": 0}}
        m.update(kw)
        self.materials.append(m)
        return len(self.materials) - 1

    def image(self, data, name="img"):
        v = self._view(data)
        self.images.append({"name": name, "bufferView": v, "mimeType": "image/png"})
        self.textures.append({"source": len(self.images) - 1})
        return len(self.textures) - 1

    def box(self, lo, hi, material=0, tris=12, uv=False):
        """A mesh whose triangle count is `tris` (flat triangles in a box)."""
        verts = [lo, hi, (lo[0], hi[1], lo[2])]
        pos = b"".join(struct.pack("<3f", *v) for v in verts)
        nrm = struct.pack("<3f", 0, 1, 0) * 3
        idx = struct.pack("<3H", 0, 1, 2) * tris
        a = len(self.accessors)
        self.accessors += [
            {"bufferView": self._view(pos), "componentType": 5126, "count": 3, "type": "VEC3",
             "min": list(lo), "max": list(hi)},
            {"bufferView": self._view(nrm), "componentType": 5126, "count": 3, "type": "VEC3"},
            {"bufferView": self._view(idx), "componentType": 5123, "count": 3 * tris, "type": "SCALAR"},
        ]
        attrs = {"POSITION": a, "NORMAL": a + 1}
        if uv:
            self.accessors.append({"bufferView": self._view(struct.pack("<6f", 0, 0, 1, 0, 0, 1)),
                                   "componentType": 5126, "count": 3, "type": "VEC2"})
            attrs["TEXCOORD_0"] = len(self.accessors) - 1
        prim = {"attributes": attrs, "indices": a + 2}
        if material is not None:
            prim["material"] = material
        self.meshes.append({"primitives": [prim]})
        return len(self.meshes) - 1

    def node(self, name, parent=None, **kw):
        n = {"name": name}
        n.update(kw)
        self.nodes.append(n)
        i = len(self.nodes) - 1
        if parent is None:
            self.roots.append(i)
        else:
            self.nodes[parent].setdefault("children", []).append(i)
        return i

    def animation(self, name, node, keys=2):
        t = len(self.accessors)
        data = struct.pack(f"<{keys}f", *[float(k) for k in range(keys)])
        self.accessors.append({"bufferView": self._view(data), "componentType": 5126, "count": keys,
                               "type": "SCALAR", "min": [0], "max": [keys - 1]})
        v = len(self.accessors)
        self.accessors.append({"bufferView": self._view(struct.pack(f"<{3 * keys}f", *([0.0] * 3 * keys))),
                               "componentType": 5126, "count": keys, "type": "VEC3"})
        self.animations.append({"name": name,
                                "samplers": [{"input": t, "output": v}],
                                "channels": [{"sampler": 0, "target": {"node": node, "path": "translation"}}]})

    def doc(self):
        d = {"asset": {"version": "2.0"}, "scene": 0, "scenes": [{"nodes": self.roots}],
             "nodes": self.nodes, "meshes": self.meshes, "accessors": self.accessors,
             "bufferViews": self.views, "buffers": [{"byteLength": len(self.blob)}]}
        for k, v in (("materials", self.materials), ("images", self.images),
                     ("textures", self.textures), ("animations", self.animations)):
            if v:
                d[k] = v
        d.update(self.extra)
        return d

    def write(self, path):
        doc = json.dumps(self.doc()).encode()
        doc += b" " * (-len(doc) % 4)
        blob = bytes(self.blob) + b"\0" * (-len(self.blob) % 4)
        total = 12 + 8 + len(doc) + 8 + len(blob)
        Path(path).write_bytes(
            struct.pack("<4sII", b"glTF", 2, total)
            + struct.pack("<II", len(doc), 0x4E4F534A) + doc
            + struct.pack("<II", len(blob), 0x004E4942) + blob)


# glTF axes: X = -body y, Y = -body z, Z = body x (nose).
def good_exterior(lods=4):
    b = Builder()
    mat = b.material("paint_grey")
    for lod, tris in enumerate((1000, 500, 100, 10)[:lods]):
        # fuselage + wings: nose at z = 8.54, tail at -6.5, span 9.45, height 4.9
        b.node(f"fuselage_lod{lod}", mesh=b.box((-4.7, -1.0, -6.5), (4.7, 3.9, 8.54), mat, tris))
    pivot = b.node("hinge_rudder", rotation=[0, 0, 0, 1], translation=[0, 3, -6])
    # arrow = local +Y in the file; rudder wants body +z (down) = glTF -Y: rotate 180 deg about Z.
    b.nodes[pivot]["rotation"] = [0, 0, 1, 0]
    b.node("rudder_lod0", pivot, rotation=[0, 0, 1, 0], mesh=b.box((-0.1, 0, -1), (0.1, 2, 0), mat, 20))
    b.node("light_nav_l", translation=[-4.7, 1, 0])
    b.node("pt_gun_muzzle", translation=[-0.5, 1.2, 6])
    return b


def good_cockpit():
    b = Builder()
    mat = b.material("panel_black")
    disp = b.material("display_mfd_l")
    b.node("shell", mesh=b.box((-0.6, -0.3, 3.5), (0.6, 1.4, 5.5), mat, 100))
    b.node("pt_eye_design", translation=[0, 0.75, 4.9], rotation=[0, 0, 0, 1])
    b.node("disp_mfd_l", mesh=b.box((0.1, 0.5, 5.4), (0.3, 0.7, 5.4), disp, 2))
    pivot = b.node("ctl_gear_handle", translation=[0.2, 0.5, 5.3],
                   extras={"motion": "rotate", "stops": "0,-60", "kind": "lever", "default": 0})
    b.node("gear_handle_mesh", pivot, mesh=b.box((-0.01, -0.01, -0.01), (0.01, 0.01, 0.01), mat, 12))
    b.node("hit_gear_handle", mesh=b.box((0.1, 0.4, 5.2), (0.3, 0.6, 5.4), None, 12))
    return b


class CheckModel(unittest.TestCase):
    def run_check(self, builder, **kw):
        with tempfile.TemporaryDirectory() as d:
            p = Path(d) / "m.glb"
            builder.write(p)
            return cm.check_file(p, **kw)

    def codes(self, rep, level=None):
        return {f.code for f in rep.findings if level is None or f.level == level}

    def test_good_exterior_passes(self):
        rep = self.run_check(good_exterior())
        self.assertEqual(self.codes(rep, "error"), set(), [f.line() for f in rep.findings])
        self.assertEqual(rep.kind, "exterior")

    def test_good_cockpit_passes(self):
        rep = self.run_check(good_cockpit())
        self.assertEqual(self.codes(rep, "error"), set(), [f.line() for f in rep.findings])
        self.assertEqual(rep.kind, "cockpit")

    def test_complete_mode_demands_the_rest(self):
        rep = self.run_check(good_exterior(), complete=True)
        self.assertIn("missing", self.codes(rep, "error"))
        self.assertIn("hinge-lod", self.codes(rep, "error"))
        rep = self.run_check(good_exterior(lods=3), complete=True)
        self.assertIn("lod-missing", self.codes(rep, "error"))

    def test_scale_100x(self):
        b = good_exterior()
        for n in b.nodes:
            if "mesh" in n:
                m = b.meshes[n["mesh"]]
                acc = b.accessors[m["primitives"][0]["attributes"]["POSITION"]]
                acc["min"] = [v * 100 for v in acc["min"]]
                acc["max"] = [v * 100 for v in acc["max"]]
        self.assertIn("scale", self.codes(self.run_check(b), "error"))

    def test_nose_wrong_way(self):
        b = good_exterior()
        for m in b.meshes:
            acc = b.accessors[m["primitives"][0]["attributes"]["POSITION"]]
            acc["min"][2], acc["max"][2] = -acc["max"][2], -acc["min"][2]
        self.assertIn("axes-nose", self.codes(self.run_check(b), "error"))

    def test_origin_shifted(self):
        b = good_exterior()
        for n in b.nodes:
            if "mesh" in n and n["name"].startswith("fuselage"):
                n["translation"] = [0, 0, 3.0]
        self.assertIn("origin", self.codes(self.run_check(b), "error"))

    def test_names(self):
        b = good_exterior()
        b.node("Bolt.001")
        b.node("Mixed_Case")
        rep = self.run_check(b)
        self.assertGreaterEqual(sum(1 for f in rep.findings if f.code in ("name-dup", "name-case")), 2)

    def test_scale_and_rotation_unapplied(self):
        b = good_exterior()
        b.nodes[0]["scale"] = [1, 1, -1]
        b.nodes[1]["scale"] = [2, 2, 2]
        b.nodes[2]["rotation"] = [0.7071068, 0, 0, 0.7071068]
        c = self.codes(self.run_check(b), "error")
        self.assertTrue({"neg-scale", "unapplied-scale", "unapplied-rotation"} <= c, c)

    def test_hinge_without_children_and_wrong_arrow(self):
        b = good_exterior()
        b.nodes[4]["rotation"] = [0, 0, 0, 1]  # rudder arrow now points up, wants down
        b.node("hinge_lef_l")
        c = self.codes(self.run_check(b), "error")
        self.assertIn("arrow-sign", c)
        self.assertIn("pivot-empty", c)

    def test_mesh_on_empty_prefix(self):
        b = good_exterior()
        b.node("pt_station_1", mesh=b.box((0, 0, 0), (1, 1, 1), 0, 12))
        self.assertIn("empty-has-mesh", self.codes(self.run_check(b), "error"))

    def test_triangle_cap(self):
        b = good_exterior()
        for i, n in enumerate(b.nodes):
            if n["name"] == "fuselage_lod3":
                acc = b.accessors[b.meshes[n["mesh"]]["primitives"][0]["indices"]]
                acc["count"] = 3 * 4000
        self.assertIn("tri-cap", self.codes(self.run_check(b), "error"))

    def test_emission_needs_circuit(self):
        b = good_cockpit()
        b.material("lamp_red", emissiveFactor=[1, 0, 0])
        self.assertIn("no-circuit", self.codes(self.run_check(b), "error"))
        b = good_cockpit()
        b.material("lamp_red", emissiveFactor=[1, 0, 0], extras={"circuit": "lamp"})
        self.assertNotIn("no-circuit", self.codes(self.run_check(b)))

    def test_blend_only_for_glass(self):
        b = good_cockpit()
        b.material("smoke", alphaMode="BLEND")
        b.material("glass_canopy", alphaMode="BLEND")
        rep = self.run_check(b)
        self.assertEqual([f.where for f in rep.findings if f.code == "alpha-blend"], ["material smoke"])

    def test_textures(self):
        b = good_cockpit()
        t_bad = b.image(png(100, 64), "odd")
        t_big = b.image(png(8192, 2), "big")
        b.material("m_tex", pbrMetallicRoughness={"baseColorTexture": {"index": t_bad},
                                                  "metallicFactor": 0},
                   normalTexture={"index": t_big})
        c = self.codes(self.run_check(b), "error")
        self.assertTrue({"tex-pow2", "tex-large"} <= c, c)

    def test_jpeg_normal_map_rejected(self):
        b = good_cockpit()
        jpg = b"\xff\xd8\xff\xc0\x00\x11\x08\x00\x40\x00\x40\x03" + b"\x00" * 20
        v = b._view(jpg)
        b.images.append({"bufferView": v, "mimeType": "image/jpeg"})
        b.textures.append({"source": len(b.images) - 1})
        b.material("m_n", normalTexture={"index": len(b.textures) - 1})
        self.assertIn("tex-lossy", self.codes(self.run_check(b), "error"))

    def test_textured_material_needs_uvs(self):
        b = good_cockpit()
        t = b.image(png(64, 64))
        mi = b.material("m_tex", pbrMetallicRoughness={"baseColorTexture": {"index": t}, "metallicFactor": 0})
        b.node("panel", mesh=b.box((0, 0, 4), (1, 1, 4), mi, 12, uv=False))
        self.assertIn("no-uv", self.codes(self.run_check(b), "error"))

    def test_display_rules(self):
        b = good_cockpit()
        b.node("disp_ded", mesh=b.box((0, 0, 5), (0.2, 0.1, 5), 0, 12))
        rep = self.run_check(b)
        self.assertIn("disp-quad", self.codes(rep, "error"))
        self.assertIn("disp-material", self.codes(rep, "error"))

    def test_control_properties(self):
        b = good_cockpit()
        p = b.node("ctl_bad", extras={"motion": "spin", "kind": "dial"})
        b.node("bad_mesh", p, mesh=b.box((0, 0, 0), (0.01, 0.01, 0.01), 0, 12))
        c = self.codes(self.run_check(b), "error")
        self.assertTrue({"ctl-motion", "ctl-kind", "ctl-stops"} <= c, c)

    def test_hit_box_small_and_overlap(self):
        b = good_cockpit()
        b.node("hit_small", mesh=b.box((0.1, 0.4, 5.2), (0.105, 0.6, 5.4), None, 12))
        rep = self.run_check(b)
        self.assertIn("hit-small", self.codes(rep, "warning"))
        self.assertIn("hit-overlap", self.codes(rep, "warning"))

    def test_draco_and_skins(self):
        b = good_cockpit()
        b.extra = {"extensionsRequired": ["KHR_draco_mesh_compression"], "skins": [{"joints": [0]}]}
        c = self.codes(self.run_check(b), "error")
        self.assertTrue({"ext-forbidden", "skins"} <= c, c)

    def test_animation_rules(self):
        b = good_exterior()
        b.animation("gear_down", 0)
        b.animation("anim_gear_nose", 0, keys=1)
        c = self.codes(self.run_check(b), "error")
        self.assertTrue({"anim-name", "anim-keys"} <= c, c)

    def test_eye_in_wrong_frame(self):
        b = good_cockpit()
        for n in b.nodes:
            if n["name"] == "pt_eye_design":
                n["translation"] = [0, 0.75, 0.0]
        self.assertIn("eye-frame", self.codes(self.run_check(b), "error"))

    def test_garbage_file(self):
        with tempfile.TemporaryDirectory() as d:
            p = Path(d) / "x.glb"
            p.write_bytes(b"not a model")
            rep = cm.check_file(p)
            self.assertTrue(rep.stats.get("unreadable"))

    def test_cli_exit_codes(self):
        with tempfile.TemporaryDirectory() as d:
            good, bad = Path(d) / "good.glb", Path(d) / "bad.glb"
            good_exterior().write(good)
            b = good_exterior()
            b.node("Bad.001")
            b.write(bad)
            self.assertEqual(cm.main([str(good), "--quiet"]), 0)
            self.assertEqual(cm.main([str(bad), "--quiet"]), 1)
            self.assertEqual(cm.main([str(Path(d) / "missing.glb")]), 2)


if __name__ == "__main__":
    unittest.main()
