#!/usr/bin/env python3
"""Make the delivered F-16C cockpit and airframe into models viper loads.

    python3 tools/art/import_f16.py \\
        --cockpit F16C_Cockpit_LOD0.glb --airframe F16C_Block50_LOD0.glb

writes f16c_cockpit.glb (the cockpit with the airframe around it, for the
pilot's view) and f16c.glb (the whole jet, for the bandit) to
~/.cache/viper/models, where viper finds them.

Nothing moves in either yet: the parts are merged by material, which takes the
cockpit from 385 draws to about 20, and the gear is up. The screens (disp_*)
stay separate. The deliveries share one origin; both are moved to the flight
model's reference point (SHIFT).

Textures are written compressed (BC7, BC5 for normals): a quarter of the GPU
memory, and nothing to decode when the game starts.

Needs numpy, Pillow and etcpak.
"""

from __future__ import annotations

import argparse
import io
import json
import struct
import sys
from pathlib import Path

import etcpak
import numpy as np
from PIL import Image

# glTF axes (x left, y up, z forward), metres, from the deliveries' origin to
# the flight model's reference point: ahead by what puts the wing's edges where
# NASA TP-1538 has them (0.35 MAC), up by what puts the nozzle's centre on the
# thrust line, 0.15 m above that point.
SHIFT = np.array([0.0, 0.17, 0.157])

GEAR_PREFIXES = ("gear_", "wheel_")
# The airframe's own simple cockpit gives way to the detailed one.
SIMPLE_COCKPIT = ("cockpit", "stick", "throttle", "hud_glass")
COLOUR_TEXTURES = ("basecolor", "emissive")

VK_FORMAT = {"normal": 141, "data": 145, "colour": 146}  # BC5, BC7, BC7 sRGB

COMPONENT = {5121: np.uint8, 5123: np.uint16, 5125: np.uint32, 5126: np.float32}
WIDTH = {"SCALAR": 1, "VEC2": 2, "VEC3": 3, "VEC4": 4}


def rotation(q) -> np.ndarray:
    x, y, z, w = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


class Source:
    """A .glb with its parts in the model's frame."""

    def __init__(self, path: Path):
        data = path.read_bytes()
        magic, _, _, size, _ = struct.unpack_from("<4sIIII", data)
        if magic != b"glTF":
            raise SystemExit(f"{path}: not a .glb file")
        self.doc = json.loads(data[20 : 20 + size])
        self.binary = data[28 + size :]
        self.nodes = self.doc["nodes"]

    def accessor(self, index: int) -> np.ndarray:
        a = self.doc["accessors"][index]
        view = self.doc["bufferViews"][a["bufferView"]]
        if "byteStride" in view:
            raise SystemExit("interleaved buffers are not supported")
        width = WIDTH[a["type"]]
        start = view.get("byteOffset", 0) + a.get("byteOffset", 0)
        return np.frombuffer(self.binary, COMPONENT[a["componentType"]], a["count"] * width,
                             start).reshape(-1, width)

    def image(self, texture: int) -> tuple[str, bytes]:
        image = self.doc["images"][self.doc["textures"][texture]["source"]]
        view = self.doc["bufferViews"][image["bufferView"]]
        start = view.get("byteOffset", 0)
        return image["name"].lower(), self.binary[start : start + view["byteLength"]]

    def pose_at_end(self, clip: str, prefix: str) -> None:
        """Leave the nodes named `prefix`* as the animation `clip` ends."""
        animation = next(a for a in self.doc["animations"] if a["name"] == clip)
        for channel in animation["channels"]:
            node = self.nodes[channel["target"]["node"]]
            if node["name"].startswith(prefix):
                keys = self.accessor(animation["samplers"][channel["sampler"]]["output"])
                node[channel["target"]["path"]] = keys[-1].tolist()

    def world(self) -> dict[int, np.ndarray]:
        out = {}

        def visit(index: int, parent: np.ndarray) -> None:
            node = self.nodes[index]
            local = np.eye(4)
            local[:3, :3] = rotation(node.get("rotation", (0, 0, 0, 1))) * node.get("scale", 1.0)
            local[:3, 3] = node.get("translation", (0, 0, 0))
            out[index] = parent @ local
            for child in node.get("children", []):
                visit(child, out[index])

        for root in self.doc["scenes"][0]["nodes"]:
            visit(root, np.eye(4))
        return out

    def parts(self, skip=lambda name: False):
        """(node name, material, attributes, triangles) of every primitive."""
        for index, matrix in self.world().items():
            node = self.nodes[index]
            if "mesh" not in node or skip(node["name"]):
                continue
            turn = matrix[:3, :3]
            for prim in self.doc["meshes"][node["mesh"]]["primitives"]:
                attr = {k: self.accessor(v).astype(np.float64)
                        for k, v in prim["attributes"].items()}
                attr["POSITION"] = attr["POSITION"] @ turn.T + matrix[:3, 3]
                attr["NORMAL"] = attr["NORMAL"] @ turn.T
                material = self.doc["materials"][prim["material"]]
                tri = self.accessor(prim["indices"]).reshape(-1, 3)
                if "TANGENT" in attr:
                    attr["TANGENT"][:, :3] = attr["TANGENT"][:, :3] @ turn.T
                elif "normalTexture" in material:
                    attr["TANGENT"] = tangents(attr["POSITION"], attr["NORMAL"],
                                               attr["TEXCOORD_0"], tri)
                yield node["name"], material, attr, tri


def tangents(pos: np.ndarray, normal: np.ndarray, uv: np.ndarray, tri: np.ndarray) -> np.ndarray:
    """Tangents (xyzw) from the uv gradient of the triangles around each vertex:
    without them the engine leaves the normal map out."""
    p, t = pos[tri], uv[tri]
    e1, e2 = p[:, 1] - p[:, 0], p[:, 2] - p[:, 0]
    d1, d2 = t[:, 1] - t[:, 0], t[:, 2] - t[:, 0]
    sign = np.sign(d1[:, 0] * d2[:, 1] - d2[:, 0] * d1[:, 1])[:, None]
    along_u, along_v = np.zeros_like(pos), np.zeros_like(pos)
    for corner in range(3):
        np.add.at(along_u, tri[:, corner], (e1 * d2[:, 1:] - e2 * d1[:, 1:]) * sign)
        np.add.at(along_v, tri[:, corner], (e2 * d1[:, :1] - e1 * d2[:, :1]) * sign)
    tan = along_u - normal * (normal * along_u).sum(1, keepdims=True)
    # Without a uv gradient any direction square to the normal will do.
    spare = np.cross(normal, np.eye(3)[np.abs(normal).argmin(1)])
    tan = np.where(np.linalg.norm(tan, axis=1, keepdims=True) > 1e-12, tan, spare)
    tan /= np.linalg.norm(tan, axis=1, keepdims=True)
    # glTF's v runs down the picture, the normal map's green axis up it.
    w = np.where((np.cross(normal, tan) * along_v).sum(1) > 0.0, -1.0, 1.0)
    return np.concatenate([tan, w[:, None]], 1)


class Target:
    """The model being written: one node per batch (a material, or a screen)."""

    def __init__(self):
        self.batches = {}
        self.points = []
        self.images = {}

    def add(self, source: Source, name: str, material: dict, attr: dict, tri: np.ndarray) -> None:
        batch = self.batches.setdefault(name, (source, material, []))
        batch[2].append((attr, tri))

    def write(self, path: Path, colour_size: int, size: int) -> None:
        self.chunk = bytearray()
        self.doc = {"asset": {"version": "2.0", "generator": "viper import_f16.py"}, "scene": 0,
                    "scenes": [{"nodes": []}], "nodes": [], "meshes": [], "materials": [],
                    "accessors": [], "bufferViews": [], "images": [], "textures": [],
                    "samplers": [{"magFilter": 9729, "minFilter": 9987}],
                    "extensionsUsed": ["KHR_texture_basisu"],
                    "extensionsRequired": ["KHR_texture_basisu"]}
        self.sizes = (colour_size, size)
        self.texture_bytes = 0
        materials = {}
        triangles = 0
        for name, (source, material, pieces) in self.batches.items():
            key = (id(source), material["name"])
            if key not in materials:
                materials[key] = len(self.doc["materials"])
                self.doc["materials"].append(self.material(source, material))
            triangles += sum(len(tri) for _, tri in pieces)
            self.node(name, pieces, materials[key])
        for name, position, turn in self.points:
            self.doc["nodes"].append({"name": name, "translation": position.tolist(),
                                      "rotation": list(turn)})
        self.doc["scenes"][0]["nodes"] = list(range(len(self.doc["nodes"])))
        self.doc["buffers"] = [{"byteLength": len(self.chunk)}]
        text = json.dumps(self.doc, separators=(",", ":")).encode()
        text += b" " * (-len(text) % 4)
        path.parent.mkdir(parents=True, exist_ok=True)
        with path.open("wb") as f:
            f.write(struct.pack("<4sII", b"glTF", 2, 28 + len(text) + len(self.chunk)))
            f.write(struct.pack("<I4s", len(text), b"JSON") + text)
            f.write(struct.pack("<I4s", len(self.chunk), b"BIN\0") + self.chunk)
        print(f"{path}: {triangles:,} triangles, {len(self.batches)} draws, "
              f"{len(self.doc['images'])} textures, "
              f"about {self.texture_bytes / 1e6:.0f} MB on the GPU")

    def view(self, data: bytes) -> int:
        self.doc["bufferViews"].append({"buffer": 0, "byteOffset": len(self.chunk),
                                        "byteLength": len(data)})
        self.chunk += data + bytes(-len(data) % 4)
        return len(self.doc["bufferViews"]) - 1

    def accessor(self, values: np.ndarray, kind: str, component: int) -> int:
        entry = {"bufferView": self.view(values.astype(COMPONENT[component]).tobytes()),
                 "componentType": component, "type": kind, "count": len(values)}
        if kind == "VEC3":
            entry["min"] = values.astype(np.float32).min(0).tolist()
            entry["max"] = values.astype(np.float32).max(0).tolist()
        self.doc["accessors"].append(entry)
        return len(self.doc["accessors"]) - 1

    def node(self, name: str, pieces: list, material: int) -> None:
        offsets = np.cumsum([0] + [len(attr["POSITION"]) for attr, _ in pieces])
        tri = np.concatenate([tri + start for (_, tri), start in zip(pieces, offsets)])
        # Around its own centre: the engine sorts glass by the nodes' distance.
        position = np.concatenate([attr["POSITION"] for attr, _ in pieces])
        centre = (position.min(0) + position.max(0)) / 2
        attributes = {"POSITION": self.accessor(position - centre, "VEC3", 5126)}
        for key, kind in (("NORMAL", "VEC3"), ("TANGENT", "VEC4"), ("TEXCOORD_0", "VEC2")):
            if all(key in attr for attr, _ in pieces):
                values = np.concatenate([attr[key] for attr, _ in pieces])
                attributes[key] = self.accessor(values, kind, 5126)
        self.doc["meshes"].append({"name": name, "primitives": [
            {"attributes": attributes, "material": material,
             "indices": self.accessor(tri.reshape(-1, 1), "SCALAR", 5125)}]})
        self.doc["nodes"].append({"name": name, "mesh": len(self.doc["meshes"]) - 1,
                                  "translation": centre.tolist()})

    def material(self, source: Source, material: dict) -> dict:
        out = json.loads(json.dumps(material))
        pbr = out["pbrMetallicRoughness"]
        for slot in (out.get("normalTexture"), out.get("occlusionTexture"),
                     out.get("emissiveTexture"), pbr.get("baseColorTexture"),
                     pbr.get("metallicRoughnessTexture")):
            if slot:
                slot["index"] = self.texture(source, slot["index"])
        return out

    def texture(self, source: Source, index: int) -> int:
        name, data = source.image(index)
        if name not in self.images:
            limit = self.sizes[0] if name.endswith(COLOUR_TEXTURES[0]) else self.sizes[1]
            with Image.open(io.BytesIO(data)) as picture:
                pixels = np.asarray(picture.convert("RGB"))
            file, size = ktx2(pixels, limit, "normal" if name.endswith("_normal") else
                              "colour" if name.endswith(COLOUR_TEXTURES) else "data")
            self.texture_bytes += size
            self.images[name] = len(self.doc["images"])
            self.doc["images"].append({"name": name, "bufferView": self.view(file),
                                       "mimeType": "image/ktx2"})
            self.doc["textures"].append({"sampler": 0, "extensions": {
                "KHR_texture_basisu": {"source": self.images[name]}}})
        return self.images[name]


def ktx2(pixels: np.ndarray, limit: int, kind: str) -> tuple[bytes, int]:
    """A square RGB picture with its mips as KTX2, at most `limit` texels wide,
    and the bytes it takes on the GPU. BC7, or BC5 (x and y only) for normals.
    Without the data format descriptor, which the engine does not read."""
    size = pixels.shape[0]
    if pixels.shape[1] != size or size & (size - 1):
        raise SystemExit(f"{pixels.shape[1]} x {size} texture: a square power of two expected")
    # Colours are averaged as light, or small white lettering turns grey.
    values = np.arange(256, dtype=np.float32) / 255
    if kind == "colour":
        values = np.where(values <= 0.04045, values / 12.92, ((values + 0.055) / 1.055) ** 2.4)
    texels = values[pixels].astype(np.float32)
    levels = []
    while True:
        if size <= limit:
            levels.append(encode(texels, kind))
        if size == 1:
            break
        texels = (texels[0::2, 0::2] + texels[1::2, 0::2] + texels[0::2, 1::2]
                  + texels[1::2, 1::2]) / 4
        size //= 2
    size = 1 << (len(levels) - 1)
    header = b"\xabKTX 20\xbb\r\n\x1a\n" + struct.pack(
        "<9I4I2Q", VK_FORMAT[kind], 1, size, size, 0, 0, 1, len(levels), 0, 0, 0, 0, 0, 0, 0)
    # Vulkan copies whole blocks: every level starts at a multiple of 16.
    offset = (len(header) + 24 * len(levels) + 15) // 16 * 16
    index = b""
    for level in levels:
        index += struct.pack("<3Q", offset, len(level), len(level))
        offset += len(level)
    head = header + index
    return head + bytes(-len(head) % 16) + b"".join(levels), sum(map(len, levels))


def encode(texels: np.ndarray, kind: str) -> bytes:
    if kind == "colour":
        texels = np.where(texels <= 0.0031308, texels * 12.92,
                          1.055 * texels ** (1 / 2.4) - 0.055)
    size = max(4, texels.shape[0])  # a block is 4 x 4
    rgba = np.full((size, size, 4), 255, np.uint8)
    repeat = size // texels.shape[0]
    rgba[..., :3] = np.rint(texels * 255).astype(np.uint8).repeat(repeat, 0).repeat(repeat, 1)
    if kind == "normal":
        return etcpak.compress_bc5(rgba.tobytes(), size, size)
    return etcpak.compress_bc7(rgba.tobytes(), size, size, etcpak.BC7CompressBlockParams())


def add_cockpit(target: Target, source: Source) -> None:
    for name, material, attr, tri in source.parts():
        attr["POSITION"] = attr["POSITION"] + SHIFT
        target.add(source, name if name.startswith("disp_") else material["name"], material, attr,
                   tri)
    index = next(i for i, n in enumerate(source.nodes) if n["name"] == "pt_eye_design")
    target.points.append(("pt_eye_design", source.world()[index][:3, 3] + SHIFT,
                          source.nodes[index]["rotation"]))


def add_airframe(target: Target, source: Source, skip: tuple[str, ...]) -> None:
    source.pose_at_end("gear_retract", "door_")

    def skipped(name: str) -> bool:
        return name in skip or name.startswith(GEAR_PREFIXES)

    for _, material, attr, tri in source.parts(skipped):
        attr["POSITION"] = attr["POSITION"] + SHIFT
        target.add(source, material["name"], material, attr, tri)


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--cockpit", type=Path, required=True, help="F16C_Cockpit_LOD0.glb")
    ap.add_argument("--airframe", type=Path, required=True, help="F16C_Block50_LOD0.glb")
    ap.add_argument("--out", type=Path, default=Path.home() / ".cache" / "viper" / "models",
                    help="folder to write to (default ~/.cache/viper/models)")
    args = ap.parse_args()

    airframe = Source(args.airframe)
    cockpit = Target()
    add_cockpit(cockpit, Source(args.cockpit))
    add_airframe(cockpit, airframe, SIMPLE_COCKPIT)
    cockpit.write(args.out / "f16c_cockpit.glb", colour_size=4096, size=2048)

    jet = Target()
    add_airframe(jet, airframe, ("hud_glass",))
    jet.write(args.out / "f16c.glb", colour_size=2048, size=2048)
    return 0


if __name__ == "__main__":
    sys.exit(main())
