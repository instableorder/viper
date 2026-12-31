#!/usr/bin/env python3
"""Build the F-16 cockpit blockout (greybox) in Blender and export it.

Crude fight slice step S8 (master plan row 17). A low-poly cockpit with
every part the engine needs, named by the modelling guide: the design eye
(pt_eye_design), the three displays (disp_mfd_l, disp_mfd_r, disp_ded, each
one quad with its display_<name> material), the HUD frame and combiner glass
(glass_hud), canopy sills, consoles, seat, stick, throttle, pedals, gear
handle and the MFD and ICP buttons as ctl_ pivots with hit_ boxes. It stands
in until the owner's hand-made cockpit replaces it (DR-60), and its .blend
is a starting point for that model: same frame, same names.

Positions are estimates from public photos and drawings of the F-16
cockpit, laid out around the design eye measured on the 1976 lines drawing
(fuselage station 140, waterline 124.5: body x 4.88 m ahead of the flight
model reference point, 0.75 m above it). Nothing here is measured from
another simulator.

Frame (modelling guide): metres, origin at the flight model reference point,
nose toward Blender -Y, the pilot's right toward -X, up +Z. Dimensions in
this file are written in body axes relative to the design eye (x forward,
y right, z down), the frame the engine and the placeholder cockpit use, and
turned into Blender's frame in one place (blender()).

Run with Blender 4.2 or later (or the bpy module, 5.x):
    blender --background --python tools/art/cockpit_blockout.py -- \
        --out build/cockpit/f16c_cockpit_blockout.glb [--blend FILE.blend]
    python3 tools/art/cockpit_blockout.py --out ...      (with pip's bpy)
Then check it:
    python3 tools/art/check_model.py build/cockpit/f16c_cockpit_blockout.glb --kind cockpit
and fly with it:
    viper --fly --cockpit build/cockpit/f16c_cockpit_blockout.glb
"""

from __future__ import annotations

import argparse
import math
import sys
from pathlib import Path

import bpy

# The design eye in body axes from the reference point (modelling guide).
EYE = (4.88, 0.0, -0.75)

# Materials: name -> (sRGB base colour 0..255, alpha, roughness). Paint
# values follow the guide's albedo ranges (black panel paint sRGB 35 to 45,
# dark gull grey a little below the light grey range).
MATERIALS = {
    "cockpit_grey": ((96, 100, 102), 1.0, 0.7),
    "panel_black": ((40, 40, 42), 1.0, 0.6),
    "seat_cushion": ((72, 74, 58), 1.0, 0.9),
    "grip_black": ((36, 36, 36), 1.0, 0.5),
    "handle_red": ((150, 40, 36), 1.0, 0.5),  # the ejection handle stands out
    "display_mfd_l": ((32, 34, 34), 1.0, 0.25),
    "display_mfd_r": ((32, 34, 34), 1.0, 0.25),
    "display_ded": ((32, 34, 34), 1.0, 0.25),
    "glass_hud": ((150, 200, 170), 0.07, 0.05),
    "glass_canopy": ((230, 230, 225), 0.03, 0.05),
}


def blender(p):
    """Body axes relative to the design eye -> Blender coordinates."""
    x, y, z = EYE[0] + p[0], EYE[1] + p[1], EYE[2] + p[2]
    return (-y, -x, -z)


def linear(c):
    c = c / 255.0
    return c / 12.92 if c <= 0.04045 else ((c + 0.055) / 1.055) ** 2.4


def make_materials():
    out = {}
    for name, (rgb, alpha, rough) in MATERIALS.items():
        m = bpy.data.materials.new(name)
        m.use_nodes = True
        bsdf = m.node_tree.nodes["Principled BSDF"]
        bsdf.inputs["Base Color"].default_value = (*[linear(c) for c in rgb], 1.0)
        bsdf.inputs["Roughness"].default_value = rough
        bsdf.inputs["Metallic"].default_value = 0.0
        if alpha < 1.0:
            bsdf.inputs["Alpha"].default_value = alpha
            if hasattr(m, "surface_render_method"):
                m.surface_render_method = "BLENDED"
            if hasattr(m, "blend_method"):
                m.blend_method = "BLEND"
        m.use_backface_culling = True  # glass too: seen from inside only
        out[name] = m
    return out


class Builder:
    def __init__(self):
        self.mats = make_materials()
        self.collection = bpy.data.collections.new("cockpit")
        bpy.context.scene.collection.children.link(self.collection)

    def _link(self, obj, parent=None):
        self.collection.objects.link(obj)
        if parent is not None:
            obj.parent = parent
            obj.matrix_parent_inverse = parent.matrix_world.inverted()
        return obj

    def mesh(self, name, verts, faces, material, parent=None, uvs=None):
        """A mesh from body-relative vertices (turned into Blender's frame)."""
        me = bpy.data.meshes.new(name)
        me.from_pydata([blender(v) for v in verts], [], faces)
        if uvs is not None:
            layer = me.uv_layers.new(name="UVMap")
            for poly in me.polygons:
                for li in poly.loop_indices:
                    layer.data[li].uv = uvs[me.loops[li].vertex_index]
        if material is not None:
            me.materials.append(self.mats[material])
        me.update()
        obj = bpy.data.objects.new(name, me)
        bpy.context.view_layer.update()
        return self._link(obj, parent)

    def box(self, name, centre, size, material, pitch_deg=0.0, roll_deg=0.0, parent=None):
        """A box at `centre` with edges `size` along body x, y, z, turned by
        `pitch_deg` about body y (positive: its top leans aft) and then
        `roll_deg` about body x."""
        sx, sy, sz = (s / 2 for s in size)
        th = math.radians(pitch_deg)
        ph = math.radians(roll_deg)

        def turn(v):
            x, y, z = v
            x, z = x * math.cos(th) + z * math.sin(th), -x * math.sin(th) + z * math.cos(th)
            y, z = y * math.cos(ph) - z * math.sin(ph), y * math.sin(ph) + z * math.cos(ph)
            return (centre[0] + x, centre[1] + y, centre[2] + z)

        corners = [turn((x, y, z)) for x in (-sx, sx) for y in (-sy, sy) for z in (-sz, sz)]
        # Index = 4 ix + 2 iy + iz. Faces wound outward in body axes, which
        # stay outward in Blender (a proper rotation).
        faces = [(0, 1, 3, 2), (4, 6, 7, 5), (0, 4, 5, 1), (2, 3, 7, 6), (0, 2, 6, 4), (1, 5, 7, 3)]
        return self.mesh(name, corners, faces, material, parent)

    def empty(self, name, at, arrow, display="SINGLE_ARROW", size=0.03, props=None):
        """An empty whose arrow (local +Z) points along the body direction `arrow`."""
        obj = bpy.data.objects.new(name, None)
        obj.empty_display_type = display
        obj.empty_display_size = size
        obj.location = blender(at)
        ax, ay, az = blender_dir(arrow)
        # Rotate +Z onto the arrow: about the axis z x arrow.
        angle = math.acos(max(-1.0, min(1.0, az)))
        axis = (-ay, ax, 0.0)
        n = math.hypot(axis[0], axis[1])
        if n > 1e-9:
            obj.rotation_mode = "AXIS_ANGLE"
            obj.rotation_axis_angle = (angle, axis[0] / n, axis[1] / n, 0.0)
        elif az < 0:
            obj.rotation_mode = "AXIS_ANGLE"
            obj.rotation_axis_angle = (math.pi, 1.0, 0.0, 0.0)
        for k, v in (props or {}).items():
            obj[k] = v
        self._link(obj)
        bpy.context.view_layer.update()
        return obj

    def control(self, name, pivot, arrow, kind, stops, parts, hit_centre, hit_size,
                motion="rotate", default=0, spring=None):
        """A clickable control: ctl_<name> pivot with its meshes and hit_<name>."""
        props = {"kind": kind, "motion": motion, "stops": stops, "default": default}
        if spring is not None:
            props["spring"] = spring
        ctl = self.empty(f"ctl_{name}", pivot, arrow, props=props)
        for args in parts:
            self.box(*args, parent=ctl)
        hit = self.box(f"hit_{name}", hit_centre, hit_size, None)
        hit.display_type = "WIRE"
        hit.hide_render = True
        return ctl

    def screen(self, name, centre, width, height, pitch_deg):
        """A display quad facing the pilot, uv 0,0 at its top-left as he sees it."""
        th = math.radians(pitch_deg)
        w, h = width / 2, height / 2

        def at(dy, dz):  # dz down the screen
            return (centre[0] + dz * math.sin(th), centre[1] + dy, centre[2] + dz * math.cos(th))

        tl, tr, br, bl = at(-w, -h), at(w, -h), at(w, h), at(-w, h)
        # Counter-clockwise as the pilot sees it: tl, bl, br, tr. Blender's
        # UV origin is bottom-left and the exporter flips v, so the top-left
        # corner gets Blender uv (0, 1).
        return self.mesh(f"disp_{name}", [tl, bl, br, tr], [(0, 1, 2, 3)], f"display_{name}",
                         uvs=[(0, 1), (0, 0), (1, 0), (1, 1)])


def blender_dir(d):
    return (-d[1], -d[0], -d[2])


def panel_x(z, top_x=0.43, top_z=0.21, pitch_deg=8.0):
    """The instrument panel's aft face at height z (it leans back 8 degrees)."""
    return top_x + (z - top_z) * math.tan(math.radians(pitch_deg))


def build(b: Builder):
    # --- eye point ---------------------------------------------------------
    b.empty("pt_eye_design", (0.0, 0.0, 0.0), (1.0, 0.0, 0.0), display="ARROWS", size=0.1)

    # --- tub: floor, side walls, sills, consoles -------------------------------
    b.box("floor", (0.1, 0.0, 0.86), (2.0, 0.84, 0.02), "cockpit_grey")
    for s, side in ((-1, "l"), (1, "r")):
        b.box(f"wall_{side}", (0.0, s * 0.43, 0.55), (2.2, 0.02, 0.62), "cockpit_grey")
        b.box(f"sill_{side}", (-0.2, s * 0.41, 0.205), (1.5, 0.06, 0.07), "cockpit_grey")
        b.box(f"console_{side}", (-0.15, s * 0.31, 0.56), (0.8, 0.18, 0.32), "panel_black")
    b.box("tub_front", (1.15, 0.0, 0.55), (0.02, 0.84, 0.62), "cockpit_grey")

    # --- glareshield and instrument panel --------------------------------------
    # Its top 0.165 m below the eye at 0.56 m ahead: about 16 degrees over
    # the nose, just below the HUD's lowest symbols (-15 degrees).
    b.box("glareshield", (0.46, 0.0, 0.18), (0.20, 0.62, 0.03), "panel_black")
    b.box("glareshield_lip", (0.37, 0.0, 0.20), (0.02, 0.62, 0.05), "panel_black")
    panel_top, panel_bottom = 0.21, 0.62
    zc = (panel_top + panel_bottom) / 2
    b.box("main_panel", (panel_x(zc) + 0.015, 0.0, zc), (0.03, 0.62, panel_bottom - panel_top),
          "panel_black", pitch_deg=8.0)

    # --- MFDs: bezel frames, screens, 20 OSBs each ------------------------------
    screen = 0.1016  # 4 in active area
    bezel = 0.165
    mfd_z = 0.43
    for s, side in ((-1, "l"), (1, "r")):
        y = s * 0.165
        face = panel_x(mfd_z)
        depth = 0.02
        cx = face - depth / 2
        rim = (bezel - screen) / 2
        off = (screen + rim) / 2
        b.box(f"mfd_{side}_bezel_top", (cx, y, mfd_z - off), (depth, bezel, rim), "panel_black", 8.0)
        b.box(f"mfd_{side}_bezel_bottom", (cx, y, mfd_z + off), (depth, bezel, rim), "panel_black", 8.0)
        b.box(f"mfd_{side}_bezel_left", (cx, y - off, mfd_z), (depth, rim, screen), "panel_black", 8.0)
        b.box(f"mfd_{side}_bezel_right", (cx, y + off, mfd_z), (depth, rim, screen), "panel_black", 8.0)
        # The screen a millimetre behind the bezel's aft face.
        b.screen(f"mfd_{side}", (face - depth + 0.001, y, mfd_z), screen, screen, 8.0)
        # OSBs 1-20, clockwise from the top left; each pushes 2 mm forward.
        along = [-0.032, -0.016, 0.0, 0.016, 0.032]
        edge = screen / 2 + rim / 2
        for n in range(1, 21):
            side_i, k = (n - 1) // 5, (n - 1) % 5
            if side_i == 0:
                dy, dz = along[k], -edge
            elif side_i == 1:
                dy, dz = edge, along[k]
            elif side_i == 2:
                dy, dz = along[4 - k], edge
            else:
                dy, dz = -edge, along[4 - k]
            z = mfd_z + dz
            at = (panel_x(z) - depth - 0.004, y + dy, z)
            name = f"mfd_{side}_osb_{n:02d}"
            b.control(name, at, (1.0, 0.0, 0.0), "button", "0,0.002",
                      [(f"{name}_cap", at, (0.008, 0.010, 0.010), "grip_black", 8.0)],
                      (at[0], at[1], at[2]), (0.015, 0.015, 0.015), motion="slide", spring=0)

    # --- up-front controls: ICP keypad and the DED, under the HUD ----------------
    b.box("upfront", (0.39, 0.0, 0.2475), (0.10, 0.24, 0.085), "panel_black")
    face = 0.34
    for i, label in enumerate(["1", "2", "3", "4", "5", "6", "7", "8", "9", "0"]):
        r, c = divmod(i, 3)
        if label == "0":
            c = 1
        at = (face - 0.004, -0.085 + 0.02 * c, 0.226 + 0.018 * r)
        name = f"icp_btn_{label}"
        b.control(name, at, (1.0, 0.0, 0.0), "button", "0,0.002",
                  [(f"{name}_cap", at, (0.008, 0.014, 0.012), "grip_black")],
                  at, (0.015, 0.018, 0.016), motion="slide", spring=0)
    # The DED, 80 x 28 mm (estimate), right of the keypad.
    b.screen("ded", (face - 0.001, 0.045, 0.245), 0.080, 0.028, 0.0)

    # --- HUD: frame and combiner ---------------------------------------------------
    hx = 0.60
    half_w = hx * math.tan(math.radians(15.0)) + 0.012
    top = -hx * math.tan(math.radians(5.0)) - 0.012
    bottom = 0.165
    for s, side in ((-1, "l"), (1, "r")):
        b.box(f"hud_post_{side}", (hx, s * half_w, (top + bottom) / 2), (0.024, 0.016, bottom - top),
              "panel_black")
    b.box("hud_top", (hx, 0.0, top - 0.006), (0.024, 2 * half_w + 0.016, 0.012), "panel_black")
    b.mesh("hud_combiner", [(hx, -half_w, top), (hx, -half_w, bottom), (hx, half_w, bottom),
                            (hx, half_w, top)], [(0, 1, 2, 3)], "glass_hud")

    # --- canopy: aft bow and glass ----------------------------------------------------
    segs = 12
    for i in range(segs):
        a0, a1 = math.pi * i / segs, math.pi * (i + 1) / segs
        am = (a0 + a1) / 2
        r = 0.46
        c = (-0.62, -r * math.cos(am), 0.20 - r * math.sin(am) * 1.05)
        length = 2 * r * math.sin((a1 - a0) / 2) * 1.05 + 0.01
        b.box(f"canopy_bow_{i:02d}", c, (0.05, length, 0.05), "cockpit_grey",
              roll_deg=math.degrees(am) - 90.0)
    verts = []
    faces = []
    xs = [-0.95, -0.3, 0.3, 0.8, 1.2]
    for xi, x in enumerate(xs):
        for i in range(segs + 1):
            a = math.pi * i / segs
            shrink = 1.0 - max(0.0, x - 0.3) * 0.45  # narrows toward the windscreen
            verts.append((x, -0.47 * shrink * math.cos(a), 0.20 - 0.50 * shrink * math.sin(a)))
    for xi in range(len(xs) - 1):
        for i in range(segs):
            a = xi * (segs + 1) + i
            bq = a + segs + 1
            faces.append((a, bq, bq + 1, a + 1))  # facing in, toward the pilot
    b.mesh("canopy_glass", verts, faces, "glass_canopy")

    # --- seat --------------------------------------------------------------------------
    b.box("seat_pan", (0.10, 0.0, 0.80), (0.46, 0.46, 0.08), "seat_cushion")
    b.box("seat_back", (-0.07, 0.0, 0.36), (0.10, 0.48, 0.95), "seat_cushion", pitch_deg=30.0)
    b.box("seat_headrest", (-0.33, 0.0, -0.10), (0.12, 0.30, 0.22), "cockpit_grey", pitch_deg=30.0)
    b.box("seat_side_l", (0.0, -0.26, 0.62), (0.55, 0.04, 0.40), "cockpit_grey")
    b.box("seat_side_r", (0.0, 0.26, 0.62), (0.55, 0.04, 0.40), "cockpit_grey")
    b.box("ejection_handle", (0.36, 0.0, 0.76), (0.04, 0.16, 0.03), "handle_red")

    # --- HOTAS and pedals -----------------------------------------------------------------
    # The side stick on the right console (force sensing, static).
    b.box("stick_base", (0.18, 0.31, 0.39), (0.10, 0.08, 0.03), "grip_black")
    b.box("stick_grip", (0.19, 0.31, 0.31), (0.05, 0.04, 0.13), "grip_black", pitch_deg=-10.0)
    # Throttle on the left console: rotates forward about a lateral pivot
    # (arrow to the pilot's left, so positive moves the grip forward).
    # Stops in degrees from the modelled position (idle): off, idle, MIL, full
    # afterburner; estimates.
    pivot = (0.0, -0.31, 0.42)
    b.control("throttle", pivot, (0.0, -1.0, 0.0), "lever", "-8,0,40,52",
              [("throttle_arm", (0.0, -0.31, 0.37), (0.03, 0.03, 0.10), "grip_black"),
               ("throttle_grip", (0.01, -0.31, 0.30), (0.08, 0.05, 0.07), "grip_black")],
              (0.01, -0.31, 0.32), (0.10, 0.07, 0.14), default=1)
    # Rudder pedals slide fore and aft (arrow forward).
    b.control("pedals", (0.98, 0.0, 0.70), (1.0, 0.0, 0.0), "lever", "-0.05,0,0.05",
              [(f"pedal_{side}", (0.98, s * 0.13, 0.70), (0.03, 0.10, 0.18), "grip_black", -20.0)
               for s, side in ((-1, "l"), (1, "r"))],
              (0.98, 0.0, 0.70), (0.06, 0.38, 0.20), motion="slide", default=1)
    # Gear handle, left of the main panel: down is the modelled position.
    b.control("gear_handle", (0.44, -0.27, 0.40), (0.0, -1.0, 0.0), "lever", "0,-25",
              [("gear_handle_arm", (0.42, -0.27, 0.42), (0.05, 0.02, 0.02), "cockpit_grey"),
               ("gear_handle_knob", (0.40, -0.27, 0.42), (0.03, 0.03, 0.03), "handle_red")],
              (0.41, -0.27, 0.42), (0.06, 0.04, 0.04))


def main(argv):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--out", required=True, help="the .glb to write")
    ap.add_argument("--blend", help="also save the .blend here")
    args = ap.parse_args(argv)

    bpy.ops.wm.read_factory_settings(use_empty=True)
    bpy.context.scene.unit_settings.system = "METRIC"
    bpy.context.scene.unit_settings.scale_length = 1.0
    b = Builder()
    build(b)

    out = Path(args.out).resolve()
    out.parent.mkdir(parents=True, exist_ok=True)
    if args.blend:
        bpy.ops.wm.save_as_mainfile(filepath=str(Path(args.blend).resolve()))
    # hit_ boxes go into the file (the engine reads them; it never draws them).
    bpy.ops.export_scene.gltf(filepath=str(out), export_format="GLB", export_yup=True,
                              export_extras=True, export_apply=True, use_visible=False,
                              export_cameras=False, export_lights=False)
    tris = sum(len(p.vertices) - 2 for o in bpy.data.objects if o.type == "MESH"
               for p in o.data.polygons)
    print(f"cockpit blockout: {len(bpy.data.objects)} objects, {tris} triangles -> {out}")


if __name__ == "__main__":
    argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else sys.argv[1:]
    main(argv)
