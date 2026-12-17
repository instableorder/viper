#!/usr/bin/env python3
"""Validate a glTF 2.0 model against the Viper modelling guide.

Usage:
    check_model.py MODEL.glb [MODEL2.glb ...] [--kind exterior|cockpit|auto]
                   [--complete] [--strict] [--json] [--quiet]

Reads .glb or .gltf with the Python standard library only (no numpy, no
Blender), so it runs in CI and on the artist's machine alike. The rules are
the ones in the modelling guide (frame, names, budgets, materials); the
comments below say which section a rule comes from.

Exit status: 0 no errors, 1 at least one error (or warning with --strict),
2 a file could not be read at all.

Frames. The guide models in Blender (nose -Y, right -X, up +Z); Blender's glTF
export writes nose +Z, right -X, up +Y. The engine turns that into body axes
(x forward, y right, z down) with body = (gltf.z, -gltf.x, -gltf.y). A hinge
or slide empty's arrow (Blender local +Z) is local +Y in the glTF file.
"""

from __future__ import annotations

import argparse
import base64
import json
import math
import re
import struct
import sys
import urllib.parse
from dataclasses import dataclass, field
from pathlib import Path

# ---- Rules from the modelling guide ----------------------------------------

PREFIXES = ("hinge_", "slide_", "anim_", "ctl_", "hit_", "gauge_", "disp_",
            "lamp_", "light_", "pt_")
# Prefixes that must be empties (pivots, points) and never carry a mesh.
EMPTY_PREFIXES = ("hinge_", "slide_", "ctl_", "gauge_", "light_", "pt_")
# Pivots whose children are the moving meshes.
PIVOT_PREFIXES = ("hinge_", "slide_", "ctl_", "gauge_")

ALLOWED_EXTENSIONS = {"KHR_materials_emissive_strength", "KHR_texture_transform",
                      "KHR_texture_basisu"}
FORBIDDEN_EXTENSIONS = {"KHR_draco_mesh_compression", "EXT_meshopt_compression",
                        "KHR_mesh_quantization"}

# name -> direction the arrow must point, in body axes (x fwd, y right, z down).
# Section "Exterior hinge and slide parts". Sweep tilts real hinge lines, so
# only a clearly opposite arrow is an error.
HINGE_ARROWS = {
    "hinge_stabilator_l": (0, 1, 0), "hinge_stabilator_r": (0, 1, 0),
    "hinge_flaperon_l": (0, 1, 0), "hinge_flaperon_r": (0, 1, 0),
    "hinge_lef_l": (0, -1, 0), "hinge_lef_r": (0, -1, 0),
    "hinge_rudder": (0, 0, 1),
    "hinge_speedbrake_upper_l": (0, -1, 0), "hinge_speedbrake_upper_r": (0, -1, 0),
    "hinge_speedbrake_lower_l": (0, 1, 0), "hinge_speedbrake_lower_r": (0, 1, 0),
    "hinge_nws": (0, 0, 1),
    "hinge_wheel_nose": (0, -1, 0), "hinge_wheel_main_l": (0, -1, 0),
    "hinge_wheel_main_r": (0, -1, 0),
    "slide_strut_nose": (0, 0, -1), "slide_strut_main_l": (0, 0, -1),
    "slide_strut_main_r": (0, 0, -1),
    "hinge_fan": (1, 0, 0),
}
EXTERIOR_ANIMS = {"anim_gear_nose", "anim_gear_main_l", "anim_gear_main_r",
                  "anim_canopy", "anim_nozzle", "anim_hook"}
EXTERIOR_LIGHTS = {"light_nav_l", "light_nav_r", "light_tail", "light_strobe",
                   "light_landing", "light_taxi"}
EXTERIOR_POINTS = ({f"pt_station_{i}" for i in range(1, 10)}
                   | {"pt_station_5l", "pt_station_5r", "pt_gun_muzzle", "pt_exhaust"})
COCKPIT_REQUIRED = {"pt_eye_design", "disp_mfd_l", "disp_mfd_r", "disp_ded"}
CONTROL_KINDS = {"toggle", "rotary", "button", "lever", "thumbwheel", "cover"}
CIRCUITS = {"console", "instrument", "flood", "lamp", "formation"}

# (target triangles, hard cap, max materials) per exterior LOD; cockpit.
EXTERIOR_BUDGET = {0: (200_000, 300_000, 8), 1: (50_000, 75_000, 8),
                   2: (10_000, 15_000, 2), 3: (2_000, 3_000, 1)}
COCKPIT_BUDGET = (500_000, 800_000, 16)
EXTERIOR_TEXTURE_MB = 200
COCKPIT_TEXTURE_MB = 600
MAX_TEXTURE = 4096
MIN_HIT_BOX_M = 0.015

# Body-axes reference values (guide, "Axes and origin").
RADOME_TIP_Z = 8.54          # metres ahead of the reference point
F16_LENGTH = 15.06
EYE_GLTF = (0.0, 0.75, 4.9)  # body (4.9, 0, -0.75)

NAME_RE = re.compile(r"^[a-z][a-z0-9_]*$")
DUP_RE = re.compile(r"\.\d{3,}$")
LOD_RE = re.compile(r"_lod([0-3])$")


# ---- Results ---------------------------------------------------------------

@dataclass
class Finding:
    level: str  # "error" | "warning" | "info"
    code: str
    where: str
    message: str

    def line(self) -> str:
        return f"{self.level.upper():7s} {self.where}: {self.message} [{self.code}]"


@dataclass
class Report:
    path: str
    kind: str = "auto"
    findings: list = field(default_factory=list)
    stats: dict = field(default_factory=dict)

    def add(self, level, code, where, message):
        self.findings.append(Finding(level, code, where, message))

    def error(self, code, where, message):
        self.add("error", code, where, message)

    def warn(self, code, where, message):
        self.add("warning", code, where, message)

    def info(self, code, where, message):
        self.add("info", code, where, message)

    def count(self, level):
        return sum(1 for f in self.findings if f.level == level)


class ModelError(Exception):
    """The file cannot be read as glTF at all."""


# ---- glTF container --------------------------------------------------------

def load_gltf(path: Path):
    """Return (json dict, glb binary chunk or None)."""
    data = path.read_bytes()
    if data[:4] == b"glTF":
        if len(data) < 20:
            raise ModelError("GLB header truncated")
        version, length = struct.unpack_from("<II", data, 4)
        if version != 2:
            raise ModelError(f"GLB version {version}, expected 2")
        if length > len(data):
            raise ModelError("GLB is shorter than its header says")
        pos, doc, binary = 12, None, None
        while pos + 8 <= length:
            clen, ctype = struct.unpack_from("<II", data, pos)
            body = data[pos + 8:pos + 8 + clen]
            if ctype == 0x4E4F534A and doc is None:
                doc = json.loads(body.decode("utf-8"))
            elif ctype == 0x004E4942 and binary is None:
                binary = body
            pos += 8 + ((clen + 3) & ~3)
        if doc is None:
            raise ModelError("GLB has no JSON chunk")
        return doc, binary
    try:
        return json.loads(data.decode("utf-8")), None
    except (UnicodeDecodeError, json.JSONDecodeError) as exc:
        raise ModelError(f"not a GLB and not valid glTF JSON: {exc}") from exc


class Buffers:
    def __init__(self, doc, glb_bin, base: Path):
        self.doc, self.glb_bin, self.base = doc, glb_bin, base
        self.cache = {}

    def buffer(self, index):
        if index in self.cache:
            return self.cache[index]
        buf = self.doc["buffers"][index]
        uri = buf.get("uri")
        if uri is None:
            data = self.glb_bin
        elif uri.startswith("data:"):
            data = base64.b64decode(uri.split(",", 1)[1])
        else:
            data = (self.base / urllib.parse.unquote(uri)).read_bytes()
        self.cache[index] = data
        return data

    def view(self, index):
        bv = self.doc["bufferViews"][index]
        data = self.buffer(bv["buffer"])
        off = bv.get("byteOffset", 0)
        return data[off:off + bv["byteLength"]]

    def image(self, img):
        if "bufferView" in img:
            return self.view(img["bufferView"])
        uri = img.get("uri", "")
        if uri.startswith("data:"):
            return base64.b64decode(uri.split(",", 1)[1])
        return (self.base / urllib.parse.unquote(uri)).read_bytes()


def image_size(data: bytes):
    """(width, height, format) from the encoded bytes, or None."""
    if data[:8] == b"\x89PNG\r\n\x1a\n" and len(data) >= 24:
        w, h = struct.unpack(">II", data[16:24])
        return w, h, "png"
    if data[:3] == b"\xff\xd8\xff":
        pos = 2
        while pos + 9 < len(data):
            if data[pos] != 0xFF:
                pos += 1
                continue
            marker = data[pos + 1]
            if marker in (0xD8, 0x01) or 0xD0 <= marker <= 0xD7:
                pos += 2
                continue
            seg = struct.unpack(">H", data[pos + 2:pos + 4])[0]
            if 0xC0 <= marker <= 0xCF and marker not in (0xC4, 0xC8, 0xCC):
                h, w = struct.unpack(">HH", data[pos + 5:pos + 9])
                return w, h, "jpeg"
            pos += 2 + seg
        return None
    if data[:12] == b"\xabKTX 20\xbb\r\n\x1a\n" and len(data) >= 28:
        w, h = struct.unpack("<II", data[20:28])
        return w, h, "ktx2"
    return None


# ---- Small matrix helpers (row-major lists, column vectors) -----------------

def mat_identity():
    return [[1.0 if i == j else 0.0 for j in range(4)] for i in range(4)]


def mat_mul(a, b):
    return [[sum(a[i][k] * b[k][j] for k in range(4)) for j in range(4)] for i in range(4)]


def node_local(node):
    if "matrix" in node:
        m = node["matrix"]  # column-major
        return [[m[c * 4 + r] for c in range(4)] for r in range(4)]
    x, y, z, w = node.get("rotation", (0, 0, 0, 1))
    sx, sy, sz = node.get("scale", (1, 1, 1))
    tx, ty, tz = node.get("translation", (0, 0, 0))
    return [
        [(1 - 2 * (y * y + z * z)) * sx, 2 * (x * y - z * w) * sy, 2 * (x * z + y * w) * sz, tx],
        [2 * (x * y + z * w) * sx, (1 - 2 * (x * x + z * z)) * sy, 2 * (y * z - x * w) * sz, ty],
        [2 * (x * z - y * w) * sx, 2 * (y * z + x * w) * sy, (1 - 2 * (x * x + y * y)) * sz, tz],
        [0.0, 0.0, 0.0, 1.0],
    ]


def transform_point(m, p):
    return tuple(sum(m[i][k] * p[k] for k in range(3)) + m[i][3] for i in range(3))


def transform_dir(m, d):
    return tuple(sum(m[i][k] * d[k] for k in range(3)) for i in range(3))


def normalize(v):
    n = math.sqrt(sum(c * c for c in v))
    return tuple(c / n for c in v) if n > 1e-12 else v


def gltf_to_body(v):
    return (v[2], -v[0], -v[1])


def is_pow2(n):
    return n > 0 and (n & (n - 1)) == 0


def srgb_from_linear(c):
    c = max(0.0, min(1.0, c))
    return 255.0 * (12.92 * c if c <= 0.0031308 else 1.055 * c ** (1 / 2.4) - 0.055)


# ---- The checks ------------------------------------------------------------

class Checker:
    def __init__(self, path: Path, kind: str, complete: bool):
        self.path = path
        self.complete = complete
        self.rep = Report(str(path))
        doc, glb_bin = load_gltf(path)
        self.doc = doc
        self.buf = Buffers(doc, glb_bin, path.parent)
        self.nodes = doc.get("nodes", [])
        self.names = [n.get("name", f"<node {i}>") for i, n in enumerate(self.nodes)]
        self.parent = [-1] * len(self.nodes)
        for i, n in enumerate(self.nodes):
            for c in n.get("children", []):
                if 0 <= c < len(self.nodes):
                    self.parent[c] = i
        self.world = {}
        self.kind = kind if kind != "auto" else self.detect_kind()
        self.rep.kind = self.kind

    # -- plumbing
    def level(self):
        """Severity for 'incomplete model' findings."""
        return "error" if self.complete else "info"

    def say(self, level, code, where, msg):
        self.rep.add(level, code, where, msg)

    def detect_kind(self):
        if any(LOD_RE.search(n) for n in self.names):
            return "exterior"
        if any(n.startswith(("pt_eye", "disp_", "ctl_")) for n in self.names):
            return "cockpit"
        return "exterior"

    def world_matrix(self, i):
        if i not in self.world:
            local = node_local(self.nodes[i])
            p = self.parent[i]
            self.world[i] = local if p < 0 else mat_mul(self.world_matrix(p), local)
        return self.world[i]

    def lod_of(self, i):
        j = i
        while j >= 0:
            m = LOD_RE.search(self.names[j])
            if m:
                return int(m.group(1))
            j = self.parent[j]
        return None

    def descendants(self, i):
        out, stack = [], list(self.nodes[i].get("children", []))
        while stack:
            c = stack.pop()
            out.append(c)
            stack.extend(self.nodes[c].get("children", []))
        return out

    def mesh_bounds(self, mesh_index):
        """Local AABB of a mesh from POSITION accessor min/max, or None."""
        lo, hi = None, None
        for prim in self.doc["meshes"][mesh_index].get("primitives", []):
            acc = self.doc["accessors"][prim["attributes"]["POSITION"]]
            if "min" not in acc or "max" not in acc:
                return None
            lo = acc["min"] if lo is None else [min(a, b) for a, b in zip(lo, acc["min"])]
            hi = acc["max"] if hi is None else [max(a, b) for a, b in zip(hi, acc["max"])]
        return (lo, hi) if lo is not None else None

    def world_bounds(self, i):
        """World AABB (glTF axes) of the mesh on node i, or None."""
        b = self.nodes[i].get("mesh")
        if b is None:
            return None
        lm = self.mesh_bounds(b)
        if lm is None:
            return None
        (x0, y0, z0), (x1, y1, z1) = lm
        m = self.world_matrix(i)
        pts = [transform_point(m, (x, y, z)) for x in (x0, x1) for y in (y0, y1) for z in (z0, z1)]
        return ([min(p[k] for p in pts) for k in range(3)],
                [max(p[k] for p in pts) for k in range(3)])

    def triangles(self, mesh_index):
        total = 0
        for p, prim in enumerate(self.doc["meshes"][mesh_index].get("primitives", [])):
            mode = prim.get("mode", 4)
            n = (self.doc["accessors"][prim["indices"]]["count"] if "indices" in prim
                 else self.doc["accessors"][prim["attributes"]["POSITION"]]["count"])
            if mode == 4:
                total += n // 3
            elif mode in (5, 6):
                total += max(0, n - 2)
            else:
                self.say("error", "prim-mode", f"mesh {mesh_index} primitive {p}",
                         f"primitive mode {mode} is not a triangle list")
        return total

    # -- groups of checks
    def run(self):
        self.check_container()
        self.check_names()
        self.check_transforms()
        self.check_pivots()
        self.check_cockpit_parts()
        self.check_animations()
        self.check_materials_and_textures()
        self.check_geometry()
        self.check_frame()
        self.check_budgets()
        self.check_completeness()
        return self.rep

    def check_container(self):
        d = self.doc
        ver = d.get("asset", {}).get("version")
        if ver != "2.0":
            self.say("error", "version", "asset", f"glTF version {ver!r}, expected 2.0")
        for ext in d.get("extensionsRequired", []):
            if ext in FORBIDDEN_EXTENSIONS:
                self.say("error", "ext-forbidden", "extensionsRequired",
                         f"{ext}: the loader reads no compressed geometry (export with Compression off)")
            elif ext not in ALLOWED_EXTENSIONS:
                self.say("error", "ext-required", "extensionsRequired",
                         f"{ext} is required but the loader does not read it")
        for ext in d.get("extensionsUsed", []):
            if ext in FORBIDDEN_EXTENSIONS:
                self.say("error", "ext-forbidden", "extensionsUsed", f"{ext} is not supported")
            elif ext == "KHR_lights_punctual":
                self.say("warning", "ext-lights", "extensionsUsed",
                         "punctual lights exported; lights are light_ empties (export with lights off)")
            elif ext not in ALLOWED_EXTENSIONS:
                self.say("warning", "ext-unknown", "extensionsUsed", f"{ext} will be ignored")
        if d.get("skins"):
            self.say("error", "skins", "skins", "armatures/skins are not used; use hinge_ pivots")
        for mi, mesh in enumerate(d.get("meshes", [])):
            for pi, prim in enumerate(mesh.get("primitives", [])):
                if prim.get("targets"):
                    self.say("error", "morph", f"mesh {mi} primitive {pi}", "shape keys are not used in v1")
                if "NORMAL" not in prim["attributes"]:
                    self.say("error", "no-normals", f"mesh {mi} primitive {pi}", "no NORMAL attribute (export Normals on)")
        for i, n in enumerate(self.nodes):
            if "camera" in n:
                self.say("warning", "camera", self.names[i], "camera exported (export with Cameras off)")

    def check_names(self):
        seen = {}
        for i, name in enumerate(self.names):
            if DUP_RE.search(name):
                self.say("error", "name-dup", name, "'.001' style name; rename it before export")
            elif not NAME_RE.match(name):
                self.say("error", "name-case", name, "names are lower-case snake case")
            seen.setdefault(name, []).append(i)
        for name, idx in seen.items():
            if len(idx) > 1 and name.startswith(PREFIXES):
                self.say("error", "name-twice", name, f"{len(idx)} nodes share a name the engine looks up")
        for i, n in enumerate(self.nodes):
            name = self.names[i]
            if name.startswith(PREFIXES) and name.startswith(EMPTY_PREFIXES) and "mesh" in n:
                self.say("error", "empty-has-mesh", name,
                         "this prefix is an empty (pivot or point); put the mesh in a child")
            if name.startswith("hit_") and "mesh" not in n:
                self.say("error", "hit-no-mesh", name, "hit_ must be a mesh (a box)")
            if name.startswith(("disp_", "lamp_")) and "mesh" not in n:
                self.say("error", "no-mesh", name, f"{name.split('_')[0]}_ must be a mesh")
        for a in self.doc.get("animations", []):
            name = a.get("name", "<unnamed>")
            if DUP_RE.search(name):
                self.say("error", "name-dup", name, "'.001' style action name")
            if not name.startswith("anim_"):
                self.say("error", "anim-name", name, "actions must be named anim_<what>")

    def check_transforms(self):
        for i, n in enumerate(self.nodes):
            name = self.names[i]
            if "matrix" in n:
                self.say("warning", "matrix", name, "node uses a matrix; export decomposed TRS")
                continue
            s = n.get("scale", (1, 1, 1))
            if min(s) < 0:
                self.say("error", "neg-scale", name, "negative scale; use the Mirror modifier and apply")
            elif max(s) - min(s) > 1e-3:
                self.say("error", "nonuniform-scale", name, f"non-uniform scale {tuple(round(c, 4) for c in s)}")
            elif abs(s[0] - 1.0) > 1e-3:
                what = "mesh" if "mesh" in n else "empty"
                self.say("error", "unapplied-scale", name, f"{what} has scale {s[0]:.4g}; apply it (Ctrl+A)")
            if "mesh" in n:
                # A mesh under a rotated pivot has a local rotation that undoes
                # the pivot's; what matters is that its world rotation is none.
                w = self.world_matrix(i)
                dev = max(abs(w[r][c] - (1.0 if r == c else 0.0)) for r in range(3) for c in range(3))
                if dev > 1e-3:
                    self.say("error", "unapplied-rotation", name, "mesh is rotated in the world; apply rotation (Ctrl+A)")

    def arrow_body(self, i):
        w = self.world_matrix(i)
        return gltf_to_body(normalize(transform_dir(w, (0.0, 1.0, 0.0))))

    def check_pivots(self):
        for i, n in enumerate(self.nodes):
            name = self.names[i]
            if not name.startswith(PIVOT_PREFIXES):
                continue
            kids = self.descendants(i)
            drawn = [c for c in kids if "mesh" in self.nodes[c] and not self.names[c].startswith("hit_")]
            if not drawn and not (name.startswith("ctl_") and any(
                    "mesh" in self.nodes[c] for c in kids)):
                self.say("error", "pivot-empty", name, "pivot has no mesh children")
            extras = n.get("extras", {}) or {}
            if name.startswith(("hinge_", "gauge_")):
                self.check_limits(name, extras, "min_deg", "max_deg")
            elif name.startswith("slide_"):
                self.check_limits(name, extras, "min_m", "max_m")
            if name in HINGE_ARROWS:
                want = HINGE_ARROWS[name]
                got = self.arrow_body(i)
                dot = sum(a * b for a, b in zip(got, want))
                if dot < -0.3:
                    self.say("error", "arrow-sign", name,
                             f"arrow points the wrong way (body {tuple(round(c, 2) for c in got)}, "
                             f"expected {want}); positive motion would be reversed")
                elif dot < 0.5:
                    self.say("warning", "arrow-skew", name,
                             f"arrow is {math.degrees(math.acos(max(-1, min(1, dot)))):.0f} deg off the guide's direction")
            elif name.startswith(("hinge_", "slide_")) and self.kind == "exterior":
                self.say("info", "pivot-unknown", name, "not in the guide's hinge table; engine cannot drive it yet")

    def check_limits(self, name, extras, lo_key, hi_key):
        lo, hi = extras.get(lo_key), extras.get(hi_key)
        if (lo is None) != (hi is None):
            self.say("error", "limits", name, f"{lo_key} and {hi_key} go together")
        elif lo is not None:
            if not all(isinstance(v, (int, float)) for v in (lo, hi)) or lo > hi:
                self.say("error", "limits", name, f"{lo_key}={lo!r} {hi_key}={hi!r} is not a range")

    def check_cockpit_parts(self):
        hits = {}
        for i, name in enumerate(self.names):
            if name.startswith("hit_"):
                hits[name[4:]] = i
        boxes = []
        for name, i in hits.items():
            wb = self.world_bounds(i)
            if wb is None:
                continue
            ext = [h - l for l, h in zip(*wb)]
            if min(ext) < MIN_HIT_BOX_M - 1e-6:
                self.say("warning", "hit-small", f"hit_{name}",
                         f"click box is {min(ext) * 1000:.0f} mm on its thinnest side; guide asks 15 mm or more")
            boxes.append((name, wb))
        for a in range(len(boxes)):
            for b in range(a + 1, len(boxes)):
                (na, (la, ha)), (nb, (lb, hb)) = boxes[a], boxes[b]
                if all(la[k] < hb[k] - 1e-4 and lb[k] < ha[k] - 1e-4 for k in range(3)):
                    self.say("warning", "hit-overlap", f"hit_{na}", f"overlaps hit_{nb}")
        for i, n in enumerate(self.nodes):
            name = self.names[i]
            if name.startswith("ctl_"):
                x = n.get("extras", {}) or {}
                if name[4:] not in hits:
                    self.say("warning", "ctl-no-hit", name, f"no click volume hit_{name[4:]}")
                motion = x.get("motion", "rotate")
                if motion not in ("rotate", "slide"):
                    self.say("error", "ctl-motion", name, f"motion={motion!r}, expected rotate or slide")
                if x.get("kind") not in CONTROL_KINDS:
                    self.say("error", "ctl-kind", name, f"kind={x.get('kind')!r}, expected one of {sorted(CONTROL_KINDS)}")
                stops = x.get("stops")
                try:
                    vals = [float(v) for v in str(stops).split(",")] if stops is not None else None
                except ValueError:
                    vals = None
                if not vals:
                    self.say("error", "ctl-stops", name, f"stops={stops!r}, expected a comma list of numbers")
                else:
                    for key in ("default", "spring"):
                        if key in x and not (isinstance(x[key], (int, float)) and 0 <= x[key] < len(vals)):
                            self.say("error", "ctl-index", name, f"{key}={x[key]!r} is not an index into stops")
            elif name.startswith("disp_"):
                dname = name[5:]
                tris = self.triangles(n["mesh"]) if "mesh" in n else 0
                if tris != 2:
                    self.say("error", "disp-quad", name, f"display must be one flat quad (2 triangles), has {tris}")
                mats = {self.doc["meshes"][n["mesh"]]["primitives"][k].get("material")
                        for k in range(len(self.doc["meshes"][n["mesh"]]["primitives"]))} if "mesh" in n else set()
                mat_names = {self.doc["materials"][m].get("name") for m in mats if m is not None}
                if mat_names != {f"display_{dname}"}:
                    self.say("error", "disp-material", name,
                             f"material must be display_{dname}, found {sorted(map(str, mat_names))}")
            elif name.startswith("light_") and self.kind == "exterior" and name not in EXTERIOR_LIGHTS:
                self.say("info", "light-unknown", name, "not one of the guide's exterior lights")
            elif name.startswith("pt_") and name not in EXTERIOR_POINTS and name != "pt_eye_design":
                self.say("info", "pt-unknown", name, "not a point the guide lists")

    def check_animations(self):
        for a in self.doc.get("animations", []):
            name = a.get("name", "<unnamed>")
            for ch in a.get("channels", []):
                path = ch["target"]["path"]
                if path == "weights":
                    self.say("error", "anim-weights", name, "shape-key animation is not used")
                if ch["target"].get("node") is None:
                    self.say("warning", "anim-target", name, "channel without a target node")
            for s in a.get("samplers", []):
                if self.doc["accessors"][s["input"]]["count"] < 2:
                    self.say("error", "anim-keys", name, "needs at least two keyframes (state 0 and state 1)")
            if self.kind == "exterior" and name.startswith("anim_") and name not in EXTERIOR_ANIMS:
                self.say("info", "anim-unknown", name, "not one of the guide's actions")

    def check_materials_and_textures(self):
        mats = self.doc.get("materials", [])
        tex = self.doc.get("textures", [])
        images = self.doc.get("images", [])
        used_images = {}  # image index -> set of roles
        for mi, m in enumerate(mats):
            name = m.get("name", f"<material {mi}>")
            where = f"material {name}"
            if DUP_RE.search(name):
                self.say("error", "name-dup", where, "'.001' style material name")
            pbr = m.get("pbrMetallicRoughness", {})
            mode = m.get("alphaMode", "OPAQUE")
            if mode == "BLEND" and not name.startswith("glass_"):
                self.say("error", "alpha-blend", where, "blended transparency is only for glass_* materials")
            if name.startswith("glass_") and mode != "BLEND":
                self.say("warning", "glass-opaque", where, "glass_* material is not alpha blended")
            if m.get("doubleSided"):
                self.say("warning", "double-sided", where, "backface culling is off; turn it on in the material")
            rmtex = "metallicRoughnessTexture" in pbr
            met = pbr.get("metallicFactor", 1.0)
            if not rmtex and met not in (0, 0.0, 1, 1.0):
                self.say("warning", "metallic", where, f"metallic {met}; use 0 or 1")
            extras = m.get("extras", {}) or {}
            emissive = (any(c > 0 for c in m.get("emissiveFactor", (0, 0, 0)))
                        or "emissiveTexture" in m)
            if emissive:
                circuit = extras.get("circuit")
                if circuit not in CIRCUITS:
                    self.say("error", "no-circuit", where,
                             f"emissive material needs custom property circuit in {sorted(CIRCUITS)}, found {circuit!r}")
            elif "baseColorTexture" not in pbr and not name.startswith(("glass_", "display_")):
                bc = pbr.get("baseColorFactor", (1, 1, 1, 1))[:3]
                s = [srgb_from_linear(c) for c in bc]
                if max(s) < 30:
                    self.say("warning", "albedo-dark", where, "base colour darker than sRGB 30")
                elif min(s) > 240:
                    self.say("warning", "albedo-bright", where, "base colour brighter than sRGB 240")
            for slot, role in (("baseColorTexture", "color"), ("metallicRoughnessTexture", "data"),
                               ("normalTexture", "normal"), ("occlusionTexture", "data"),
                               ("emissiveTexture", "color")):
                t = pbr.get(slot) if slot in pbr else m.get(slot)
                if t is None:
                    continue
                ti = t["index"]
                if ti >= len(tex):
                    self.say("error", "texture-ref", where, f"{slot} points at a missing texture")
                    continue
                src = tex[ti].get("source")
                if src is None:
                    src = (tex[ti].get("extensions", {}).get("KHR_texture_basisu", {}).get("source"))
                if src is not None:
                    used_images.setdefault(src, set()).add(role)
        self.rep.stats["materials"] = len(mats)

        total_bytes = 0.0
        for ii, img in enumerate(images):
            where = f"image {img.get('name', ii)}"
            try:
                info = image_size(self.buf.image(img))
            except (OSError, KeyError, ValueError) as exc:
                self.say("error", "image-read", where, f"cannot read image: {exc}")
                continue
            if info is None:
                self.say("error", "image-format", where, "not a PNG, JPEG or KTX2 image")
                continue
            w, h, fmt = info
            if not (is_pow2(w) and is_pow2(h)):
                self.say("error", "tex-pow2", where, f"{w}x{h} is not a power of two")
            if max(w, h) > MAX_TEXTURE:
                self.say("error", "tex-large", where, f"{w}x{h} is over {MAX_TEXTURE}")
            if is_pow2(w) and is_pow2(h) and max(w, h) != 2 * min(w, h) and w != h and max(w, h) <= MAX_TEXTURE:
                self.say("warning", "tex-aspect", where, f"{w}x{h}: square or 2:1 expected")
            roles = used_images.get(ii, set())
            if fmt == "jpeg" and roles & {"normal", "data"}:
                self.say("error", "tex-lossy", where, "JPEG used for a normal, roughness or occlusion map; use PNG")
            if ii in used_images:
                total_bytes += w * h * 4 / 3  # BC7 or BC5: 1 byte per texel, plus mips
        mb = total_bytes / 2**20
        self.rep.stats["texture_mb"] = round(mb, 1)
        self.rep.stats["images"] = len(images)
        cap = COCKPIT_TEXTURE_MB if self.kind == "cockpit" else EXTERIOR_TEXTURE_MB
        if mb > cap:
            self.say("error", "tex-budget", "textures", f"about {mb:.0f} MB after BC7/BC5, budget is {cap} MB")

    def check_geometry(self):
        mats = self.doc.get("materials", [])
        for i, n in enumerate(self.nodes):
            if "mesh" not in n:
                continue
            for pi, prim in enumerate(self.doc["meshes"][n["mesh"]].get("primitives", [])):
                mi = prim.get("material")
                if mi is None:
                    if not self.names[i].startswith("hit_"):
                        self.say("warning", "no-material", self.names[i], f"primitive {pi} has no material")
                    continue
                m = mats[mi]
                pbr = m.get("pbrMetallicRoughness", {})
                textured = any(k in pbr for k in ("baseColorTexture", "metallicRoughnessTexture")) or \
                    any(k in m for k in ("normalTexture", "emissiveTexture", "occlusionTexture"))
                if textured and "TEXCOORD_0" not in prim["attributes"]:
                    self.say("error", "no-uv", self.names[i], f"material {m.get('name')} is textured but the mesh has no UVs")
                if "normalTexture" in m and "TANGENT" not in prim["attributes"]:
                    self.say("warning", "no-tangents", self.names[i],
                             "normal-mapped mesh has no tangents (export Tangents on)")

    def check_frame(self):
        meshes = [i for i, n in enumerate(self.nodes) if "mesh" in n]
        use = meshes
        if self.kind == "exterior":
            lod0 = [i for i in meshes if self.lod_of(i) == 0]
            use = lod0 or meshes
            use = [i for i in use if not self.names[i].startswith("hit_")]
        bounds = [b for b in (self.world_bounds(i) for i in use) if b]
        if not bounds:
            if meshes:
                self.say("warning", "no-bounds", "geometry", "POSITION accessors have no min/max; cannot check frame")
            return
        lo = [min(b[0][k] for b in bounds) for k in range(3)]
        hi = [max(b[1][k] for b in bounds) for k in range(3)]
        ext = [h - l for l, h in zip(lo, hi)]
        self.rep.stats["bounds_gltf_m"] = {"min": [round(v, 2) for v in lo], "max": [round(v, 2) for v in hi]}
        if self.kind == "exterior":
            length, span, height = ext[2], ext[0], ext[1]
            if not (F16_LENGTH * 0.6 < length < F16_LENGTH * 1.5):
                scale = length / F16_LENGTH
                hint = " (100x too big? 0.01 too small? check Unit Scale 1.0)" if scale > 5 or scale < 0.2 else ""
                self.say("error", "scale", "model",
                         f"length along the nose axis is {length:.2f} m, an F-16 is about {F16_LENGTH} m{hint}")
                return
            if hi[2] < abs(lo[2]) - 1.0:
                self.say("error", "axes-nose", "model",
                         f"nose seems to point along -Z (extent {lo[2]:.1f}..{hi[2]:.1f} m); "
                         "export with +Y Up and model the nose toward Blender -Y")
            elif abs(hi[2] - RADOME_TIP_Z) > 1.5:
                self.say("error", "origin", "model",
                         f"radome tip is {hi[2]:.2f} m ahead of the origin, expected about {RADOME_TIP_Z} (flight model reference point)")
            elif abs(hi[2] - RADOME_TIP_Z) > 0.5:
                self.say("warning", "origin", "model", f"radome tip is {hi[2]:.2f} m ahead of the origin, guide says {RADOME_TIP_Z}")
            if abs((lo[0] + hi[0]) / 2) > 0.3:
                self.say("warning", "centreline", "model", f"wings are not centred: x extent {lo[0]:.2f}..{hi[0]:.2f} m")
            if not 8.0 < span < 12.0:
                self.say("warning", "span", "model", f"span {span:.2f} m, an F-16 is about 9.45 m (11 with tip missiles)")
            if not 3.5 < height < 6.0:
                self.say("warning", "height", "model", f"height {height:.2f} m, an F-16 is about 4.9 m")
        else:
            if max(ext) > 8.0:
                self.say("error", "scale", "model", f"cockpit extent {max(ext):.1f} m; metres expected (Unit Scale 1.0)")
            centre = [(l + h) / 2 for l, h in zip(lo, hi)]
            d = math.dist(centre, EYE_GLTF)
            if d > 3.0:
                self.say("error", "origin", "model",
                         f"cockpit is {d:.1f} m from the design eye position; "
                         "it must sit in the aircraft frame (origin at the flight model reference point)")
        eye = self.find("pt_eye_design")
        if eye is not None:
            pos = transform_point(self.world_matrix(eye), (0, 0, 0))
            d = math.dist(pos, EYE_GLTF)
            if d > 2.0:
                self.say("error", "eye-frame", "pt_eye_design", f"{d:.2f} m from the guide's design eye; wrong frame?")
            elif d > 0.6:
                self.say("warning", "eye-far", "pt_eye_design", f"{d:.2f} m from the guide's estimate (fine if measured)")
            fwd = gltf_to_body(normalize(transform_dir(self.world_matrix(eye), (0, 1, 0))))
            if fwd[0] < 0.5:
                self.say("warning", "eye-arrow", "pt_eye_design", "arrow should point forward")

    def find(self, name):
        for i, n in enumerate(self.names):
            if n == name:
                return i
        return None

    def check_budgets(self):
        per_lod = {k: 0 for k in range(4)}
        unlabelled = 0
        lod_materials = {k: set() for k in range(4)}
        all_materials = set()
        total = 0
        for i, n in enumerate(self.nodes):
            if "mesh" not in n or self.names[i].startswith("hit_"):
                continue
            t = self.triangles(n["mesh"])
            mats = {p.get("material") for p in self.doc["meshes"][n["mesh"]].get("primitives", [])} - {None}
            total += t
            all_materials |= mats
            lod = self.lod_of(i)
            if self.kind == "exterior":
                if lod is None:
                    unlabelled += t
                    for k in range(4):
                        per_lod[k] += t
                        lod_materials[k] |= mats
                else:
                    per_lod[lod] += t
                    lod_materials[lod] |= mats
        if self.kind == "exterior":
            if unlabelled:
                self.say("warning", "lod-unlabelled", "geometry",
                         f"{unlabelled} triangles are in meshes without a _lod0.._lod3 suffix; counted in every LOD")
            self.rep.stats["triangles_per_lod"] = per_lod
            for k, (target, cap, mat_cap) in EXTERIOR_BUDGET.items():
                t = per_lod[k]
                if t > cap:
                    self.say("error", "tri-cap", f"lod{k}", f"{t:,} triangles, hard cap {cap:,}")
                elif t > target:
                    self.say("warning", "tri-target", f"lod{k}", f"{t:,} triangles, target {target:,}")
                if len(lod_materials[k]) > mat_cap:
                    self.say("error", "mat-cap", f"lod{k}", f"{len(lod_materials[k])} materials, at most {mat_cap}")
        else:
            target, cap, mat_cap = COCKPIT_BUDGET
            self.rep.stats["triangles"] = total
            if total > cap:
                self.say("error", "tri-cap", "cockpit", f"{total:,} triangles, hard cap {cap:,}")
            elif total > target:
                self.say("warning", "tri-target", "cockpit", f"{total:,} triangles, target {target:,}")
            if len(all_materials) > mat_cap:
                self.say("error", "mat-cap", "cockpit", f"{len(all_materials)} materials, at most {mat_cap}")

    def check_completeness(self):
        lv = self.level()
        names = set(self.names)
        if self.kind == "exterior":
            lods_present = {k for k in range(4)
                            if any("mesh" in n and self.lod_of(i) == k for i, n in enumerate(self.nodes))}
            for k in range(4):
                if k not in lods_present:
                    self.say(lv, "lod-missing", f"lod{k}", "no meshes with this LOD suffix")
            for i, name in enumerate(self.names):
                if name.startswith(("hinge_", "slide_")):
                    have = {self.lod_of(c) for c in self.descendants(i) if "mesh" in self.nodes[c]}
                    miss = [k for k in (0, 1, 2) if k not in have and k in lods_present]
                    if miss and None not in have:
                        self.say(lv, "hinge-lod", name, f"moving part has no mesh in LOD {', '.join(map(str, miss))}")
            anims = {a.get("name") for a in self.doc.get("animations", [])}
            for want in sorted(EXTERIOR_ANIMS - anims):
                self.say(lv, "missing", want, "animation from the guide is missing")
            for want in sorted(set(HINGE_ARROWS) - names):
                self.say(lv, "missing", want, "hinge or slide from the guide is missing")
            for want in sorted(EXTERIOR_LIGHTS - names):
                self.say(lv, "missing", want, "light from the guide is missing")
            for want in ("pt_gun_muzzle", "pt_exhaust", "pt_station_1"):
                if want not in names:
                    self.say(lv, "missing", want, "reference point from the guide is missing")
        else:
            for want in sorted(COCKPIT_REQUIRED - names):
                lvl = "error" if want == "pt_eye_design" else lv
                self.say(lvl, "missing", want, "required by the guide")
            if "anim_canopy" not in {a.get("name") for a in self.doc.get("animations", [])}:
                self.say(lv, "missing", "anim_canopy", "animation from the guide is missing")


def check_file(path, kind="auto", complete=False) -> Report:
    try:
        return Checker(Path(path), kind, complete).run()
    except ModelError as exc:
        rep = Report(str(path))
        rep.error("unreadable", str(path), str(exc))
        rep.stats["unreadable"] = True
        return rep
    except (OSError, KeyError, IndexError, TypeError, ValueError) as exc:
        rep = Report(str(path))
        rep.error("unreadable", str(path), f"cannot parse glTF structure: {type(exc).__name__}: {exc}")
        rep.stats["unreadable"] = True
        return rep


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("models", nargs="+", help=".glb or .gltf files")
    ap.add_argument("--kind", choices=("auto", "exterior", "cockpit"), default="auto",
                    help="which budget table applies (auto: _lodN names mean exterior)")
    ap.add_argument("--complete", action="store_true",
                    help="missing LODs, hinges, animations, lights and points are errors, not warnings")
    ap.add_argument("--strict", action="store_true", help="warnings fail the run too")
    ap.add_argument("--json", action="store_true", help="machine-readable output")
    ap.add_argument("--quiet", action="store_true", help="hide info lines")
    args = ap.parse_args(argv)

    reports = [check_file(p, args.kind, args.complete) for p in args.models]
    if args.json:
        print(json.dumps([{"path": r.path, "kind": r.kind, "stats": r.stats,
                           "findings": [f.__dict__ for f in r.findings]} for r in reports], indent=1))
    else:
        for r in reports:
            print(f"== {r.path} ({r.kind})")
            for f in r.findings:
                if f.level == "info" and args.quiet:
                    continue
                print("  " + f.line())
            stats = ", ".join(f"{k}={v}" for k, v in r.stats.items())
            print(f"  {r.count('error')} errors, {r.count('warning')} warnings. {stats}")
    if any(r.stats.get("unreadable") for r in reports):
        return 2
    bad = any(r.count("error") or (args.strict and r.count("warning")) for r in reports)
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
