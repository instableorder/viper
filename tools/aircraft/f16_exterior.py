"""Build an original mid-detail F-16C Block 50/52 exterior in Blender.

Run headless:

    blender -b --python-exit-code 1 -P tools/aircraft/f16_exterior.py -- \
        --out build/f16 [--render] [--samples 64] [--gpu] [--res 1920x1080]

or with the pip module: python tools/aircraft/f16_exterior.py --out build/f16

Everything is generated from numbers in this file. Sources (see README.md):
  * NASA TP-1538, figure 2 three-view (US Government work): overall length,
    planform stations, side profile, tail positions; table I: span 9.144 m,
    wing area 27.87 m^2, MAC 3.45 m, reference CG 0.35 MAC.
  * Published F-16 general data: aspect ratio 3.0, taper 0.2275, leading-edge
    sweep 40 deg, NACA 64A204 section, fin leading-edge sweep 47.5 deg,
    stabilator anhedral 10 deg, tyre sizes.
  * data/fm/estimated/f16_gear.csv for the gear stations, so the model stands
    on the same contact points as the flight model.
No geometry, texture or value comes from any other simulator.

Frames
  Station frame (used for all numbers below): x aft from the radome tip (m),
  y to the pilot's right, z up from the engine thrust line.
  Model frame (Blender): origin at the FM reference CG (0.35 MAC), +Z up,
  nose toward -Y, pilot's right toward -X. Blender's glTF exporter turns this
  into glTF +Y up with the nose toward +Z (the glTF "front"). In FM body axes
  (x fwd, y right, z down) a glTF point (gx, gy, gz) is (gz, -gx, -gy).
"""

import argparse
import json
import math
import os
import sys

import bpy  # noqa: I001 (bpy must load before bmesh in the pip module)
import bmesh
from mathutils import Matrix, Vector

# --------------------------------------------------------------------------
# Reference geometry (station frame, metres)
# --------------------------------------------------------------------------

# Wing: TP-1538 table I and published planform data.
SPAN = 9.144
WING_AREA = 27.87
TAPER = 0.2275
LE_SWEEP = math.radians(40.0)
ROOT_CHORD = 2.0 * WING_AREA / (SPAN * (1.0 + TAPER))  # 4.97 m at centreline
TIP_CHORD = ROOT_CHORD * TAPER
HALF_SPAN = SPAN / 2.0
# Leading edge at the centreline, from the three-view: the LEX meets the wing
# leading edge at station 7.29, 1.57 m outboard.
X_LE0 = 7.29 - 1.57 * math.tan(LE_SWEEP)
X_TE = X_LE0 + ROOT_CHORD  # straight trailing edge (zero sweep), ~10.94
MAC = (2.0 / 3.0) * ROOT_CHORD * (1 + TAPER + TAPER**2) / (1 + TAPER)
Y_MAC = (SPAN / 6.0) * (1 + 2 * TAPER) / (1 + TAPER)
X_CG = X_LE0 + Y_MAC * math.tan(LE_SWEEP) + 0.35 * MAC
# Reference CG sits 0.30 m under the thrust line (estimate; puts the design
# eye about 0.95 m above it, as the renderer assumes).
Z_CG = -0.30
Z_WING = -0.18  # wing / LEX plane

# Gear stations from data/fm/estimated/f16_gear.csv (body axes at the CG).
NOSE_X = X_CG - 3.40
MAIN_X = X_CG + 0.60
MAIN_Y = 1.18
Z_GROUND = Z_CG - 1.80  # static stroke: CG about 1.8 m over the contact point


def to_model(p):
    """Station frame -> Blender model frame."""
    return Vector((-p[1], p[0] - X_CG, p[2] - Z_CG))


# --------------------------------------------------------------------------
# Small maths helpers
# --------------------------------------------------------------------------


def pchip(table):
    """Monotone cubic interpolation over [(x, v), ...]; clamps outside."""
    xs = [t[0] for t in table]
    vs = [t[1] for t in table]
    n = len(xs)
    h = [xs[i + 1] - xs[i] for i in range(n - 1)]
    d = [(vs[i + 1] - vs[i]) / h[i] for i in range(n - 1)]
    m = [0.0] * n
    m[0], m[-1] = d[0], d[-1]
    for i in range(1, n - 1):
        if d[i - 1] * d[i] <= 0:
            m[i] = 0.0
        else:
            w1 = 2 * h[i] + h[i - 1]
            w2 = h[i] + 2 * h[i - 1]
            m[i] = (w1 + w2) / (w1 / d[i - 1] + w2 / d[i])

    def f(x):
        if x <= xs[0]:
            return vs[0]
        if x >= xs[-1]:
            return vs[-1]
        i = 0
        while xs[i + 1] < x:
            i += 1
        t = (x - xs[i]) / h[i]
        t2, t3 = t * t, t * t * t
        return ((2 * t3 - 3 * t2 + 1) * vs[i] + (t3 - 2 * t2 + t) * h[i] * m[i]
                + (-2 * t3 + 3 * t2) * vs[i + 1] + (t3 - t2) * h[i] * m[i + 1])

    return f


def lerp(a, b, t):
    return a + (b - a) * t


def smoothstep(a, b, x):
    t = min(1.0, max(0.0, (x - a) / (b - a)))
    return t * t * (3 - 2 * t)


# --------------------------------------------------------------------------
# Fuselage definition (station frame). Values read off the TP-1538 three-view
# at 300 dpi (side view 80.45 px/m, plan view 83 px/m) and smoothed.
# --------------------------------------------------------------------------

F_TOP = pchip([(0.0, -0.50), (0.35, -0.36), (0.9, -0.17), (1.6, 0.04),
               (2.3, 0.22), (2.9, 0.36), (4.0, 0.44), (5.2, 0.50),
               (5.8, 0.58), (6.5, 0.70), (7.5, 0.70), (9.0, 0.66),
               (11.0, 0.62), (12.6, 0.60), (13.6, 0.57), (14.3, 0.53)])
F_BOT = pchip([(0.0, -0.50), (0.4, -0.60), (1.2, -0.68), (2.4, -0.70),
               (3.6, -0.66), (4.4, -0.66), (5.2, -0.84), (6.0, -0.98),
               (6.8, -1.02), (10.8, -1.02), (12.0, -0.92), (13.0, -0.74),
               (13.8, -0.60), (14.3, -0.53)])
F_HALFW = pchip([(0.0, 0.0), (0.35, 0.16), (0.9, 0.28), (1.6, 0.38),
                 (2.4, 0.46), (3.4, 0.52), (4.6, 0.56), (6.0, 0.60),
                 (7.5, 0.68), (9.5, 0.76), (11.5, 0.76), (12.8, 0.70),
                 (13.6, 0.62), (14.3, 0.56)])
# Height of the widest line (body "equator") and the LEX/shelf plane.
F_MID = pchip([(0.0, -0.50), (1.0, -0.42), (2.4, -0.26), (3.4, -0.20),
               (11.0, -0.16), (13.0, -0.06), (14.3, 0.0)])
F_LEXZ = pchip([(0.0, -0.50), (1.0, -0.40), (2.4, -0.24), (3.4, -0.19),
                (9.0, Z_WING), (11.5, -0.14), (13.5, -0.10), (14.3, -0.06)])
# Half-width of the LEX / wing-root / aft shelf (plan view).
F_LEXW = pchip([(0.0, 0.0), (0.35, 0.17), (0.9, 0.30), (1.6, 0.41),
                (2.4, 0.50), (3.2, 0.58), (3.8, 0.69), (4.8, 0.95),
                (5.6, 1.20), (6.5, 1.42), (7.29, 1.57), (8.0, 1.52),
                (9.2, 1.36), (10.5, 1.30), (13.9, 1.30), (14.15, 0.95),
                (14.3, 0.62)])
# Half-thickness of the LEX blade / shelf.
F_LEXT = pchip([(0.0, 0.02), (2.4, 0.04), (5.0, 0.05), (7.3, 0.07),
                (10.5, 0.12), (13.0, 0.16), (14.3, 0.18)])
# Superellipse exponents (upper / lower half).
F_NUP = pchip([(0.0, 2.0), (1.5, 2.2), (2.6, 3.2), (5.6, 3.2), (6.6, 2.4),
               (14.3, 2.3)])
F_NLO = pchip([(0.0, 2.0), (2.0, 2.2), (4.5, 2.4), (6.5, 3.0), (11.5, 3.0),
               (13.5, 2.4), (14.3, 2.2)])

RING_N = 96  # points around a fuselage ring


def _ring_angles(n):
    """Angles round a ring, clustered near the horizontal so the LEX stays sharp."""
    out = []
    for i in range(n):
        u = i / n * 2 * math.pi  # 0 = right side horizontal, counter-clockwise
        # warp: dense near 0 and pi
        out.append(u - 0.42 * math.sin(2 * u))
    return out


ANGLES = _ring_angles(RING_N)


def _superellipse_r(c, s, a, b, n):
    if a <= 1e-9 or b <= 1e-9:
        return 0.0
    return (abs(c / a) ** n + abs(s / b) ** n) ** (-1.0 / n)


def _ellipse_ray(c, s, a, b, d):
    """Distance along (c, s) from origin to ellipse (y/a)^2 + ((z-d)/b)^2 = 1."""
    if a <= 1e-9 or b <= 1e-9:
        return 0.0
    A = c * c / (a * a) + s * s / (b * b)
    B = -2.0 * s * d / (b * b)
    C = d * d / (b * b) - 1.0
    disc = B * B - 4 * A * C
    if disc < 0:
        return 0.0
    return max(0.0, (-B + math.sqrt(disc)) / (2 * A))


def fuselage_section(x):
    """(y, z) points of the fuselage ring at station x, right side first."""
    zt, zb, zm = F_TOP(x), F_BOT(x), F_MID(x)
    w, wl, tl, zl = F_HALFW(x), F_LEXW(x), F_LEXT(x), F_LEXZ(x)
    nu, nl = F_NUP(x), F_NLO(x)
    wl = max(wl, w + 0.01)
    pts = []
    for th in ANGLES:
        c, s = math.cos(th), math.sin(th)
        if s >= 0:
            ra = _superellipse_r(c, s, w, zt - zm, nu)
        else:
            ra = _superellipse_r(c, s, w, zm - zb, nl)
        rb = _ellipse_ray(c, s, wl, tl, zl - zm)
        k = 8.0
        r = (ra ** k + rb ** k) ** (1.0 / k)
        pts.append((r * c, zm + r * s))
    return pts


def body_halfwidth_at(x, z):
    """Fuselage half-width at height z (used to seat the canopy)."""
    pts = fuselage_section(x)
    best = 0.0
    n = len(pts)
    for i in range(n):
        (y0, z0), (y1, z1) = pts[i], pts[(i + 1) % n]
        if (z0 - z) * (z1 - z) <= 0 and z0 != z1:
            y = y0 + (y1 - y0) * (z - z0) / (z1 - z0)
            best = max(best, abs(y))
    return best


# --------------------------------------------------------------------------
# Mesh building
# --------------------------------------------------------------------------

MATS = {}


def material(name, color, rough=0.5, metal=0.0, transmission=0.0, ior=1.45,
             alpha=1.0, emission=None):
    if name in MATS:
        return MATS[name]
    m = bpy.data.materials.new(name)
    m.use_nodes = True
    bsdf = m.node_tree.nodes.get("Principled BSDF")
    bsdf.inputs["Base Color"].default_value = (*color, 1.0)
    bsdf.inputs["Roughness"].default_value = rough
    bsdf.inputs["Metallic"].default_value = metal
    bsdf.inputs["IOR"].default_value = ior
    for key in ("Transmission Weight", "Transmission"):
        if key in bsdf.inputs:
            bsdf.inputs[key].default_value = transmission
            break
    if alpha < 1.0:
        bsdf.inputs["Alpha"].default_value = alpha
    if emission is not None:
        bsdf.inputs["Emission Color"].default_value = (*emission, 1.0)
        bsdf.inputs["Emission Strength"].default_value = 1.0
    m.diffuse_color = (*color, 1.0)
    MATS[name] = m
    return m


def make_materials():
    # Linear-space colours. Two-tone grey close to the common F-16 scheme
    # (light FS 36375/36270-like and darker FS 36118-like), generic values.
    material("paint_light", (0.17, 0.185, 0.20), rough=0.55)
    material("paint_dark", (0.075, 0.085, 0.095), rough=0.55)
    material("radome", (0.15, 0.165, 0.175), rough=0.5)
    material("antiglare", (0.02, 0.02, 0.022), rough=0.7)
    material("canopy", (0.95, 0.80, 0.50), rough=0.03, transmission=1.0,
             ior=1.5)
    material("canopy_frame", (0.10, 0.11, 0.12), rough=0.5)
    material("intake_inner", (0.60, 0.60, 0.58), rough=0.6)
    material("fan_face", (0.02, 0.02, 0.02), rough=0.6, metal=0.8)
    material("nozzle", (0.30, 0.28, 0.26), rough=0.45, metal=1.0)
    material("nozzle_inner", (0.06, 0.05, 0.045), rough=0.6, metal=0.6)
    material("gear_white", (0.72, 0.72, 0.70), rough=0.4)
    material("chrome", (0.80, 0.80, 0.80), rough=0.15, metal=1.0)
    material("tyre", (0.015, 0.015, 0.015), rough=0.85)
    material("missile", (0.62, 0.63, 0.62), rough=0.45)
    material("pitot", (0.55, 0.55, 0.55), rough=0.3, metal=1.0)
    material("light_red", (0.8, 0.02, 0.02), rough=0.2,
             emission=(0.6, 0.0, 0.0))
    material("light_green", (0.02, 0.8, 0.05), rough=0.2,
             emission=(0.0, 0.5, 0.0))


def new_object(name, parent=None):
    me = bpy.data.meshes.new(name)
    ob = bpy.data.objects.new(name, me)
    bpy.context.scene.collection.objects.link(ob)
    if parent is not None:
        ob.parent = parent
    return ob


def build_mesh(ob, verts, faces, face_mats, mat_names, smooth_angle=None):
    """verts in station frame; faces index lists; face_mats per-face index."""
    me = ob.data
    me.from_pydata([to_model(v) for v in verts], [], faces)
    me.update()
    for name in mat_names:
        me.materials.append(MATS[name])
    for poly, mi in zip(me.polygons, face_mats):
        poly.material_index = mi
    bm = bmesh.new()
    bm.from_mesh(me)
    bmesh.ops.remove_doubles(bm, verts=bm.verts, dist=1e-5)
    bmesh.ops.dissolve_degenerate(bm, edges=bm.edges, dist=1e-6)
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    bm.to_mesh(me)
    bm.free()
    me.update()
    for p in me.polygons:
        p.use_smooth = True
    if smooth_angle is not None:
        me.set_sharp_from_angle(angle=math.radians(smooth_angle))
    return ob


def loft(rings, close_start=False, close_end=False, closed_ring=True,
         ring_mats=None, cap_mats=(0, 0)):
    """Quads between consecutive rings (same point count). Returns verts,
    faces, face material indices. ring_mats(i, j) -> material index of the
    face between ring i and i+1 starting at point j."""
    verts, faces, fm = [], [], []
    n = len(rings[0])
    for r in rings:
        assert len(r) == n
        verts.extend(r)
    seg = n if closed_ring else n - 1
    for i in range(len(rings) - 1):
        a0, b0 = i * n, (i + 1) * n
        for j in range(seg):
            j1 = (j + 1) % n
            faces.append([a0 + j, a0 + j1, b0 + j1, b0 + j])
            fm.append(ring_mats(i, j) if ring_mats else 0)
    if close_start:
        c = sum((Vector(p) for p in rings[0]), Vector()) / n
        ci = len(verts)
        verts.append(tuple(c))
        for j in range(seg):
            faces.append([ci, (j + 1) % n, j])
            fm.append(cap_mats[0])
    if close_end:
        c = sum((Vector(p) for p in rings[-1]), Vector()) / n
        ci = len(verts)
        verts.append(tuple(c))
        base = (len(rings) - 1) * n
        for j in range(seg):
            faces.append([ci, base + j, base + (j + 1) % n])
            fm.append(cap_mats[1])
    return verts, faces, fm


def lathe(profile, origin, axis, n=32, close_start=True, close_end=True,
          mat=0, phase=0.0):
    """Surface of revolution; profile is [(t, r), ...] along axis."""
    origin, axis = Vector(origin), Vector(axis).normalized()
    u = axis.orthogonal().normalized()
    v = axis.cross(u).normalized()
    rings = []
    for t, r in profile:
        ring = []
        for k in range(n):
            ph = phase + 2 * math.pi * k / n
            p = origin + axis * t + (u * math.cos(ph) + v * math.sin(ph)) * r
            ring.append(tuple(p))
        rings.append(ring)
    return loft(rings, close_start, close_end, ring_mats=lambda i, j: mat,
                cap_mats=(mat, mat))


def merge(*parts):
    verts, faces, fm = [], [], []
    for v, f, m in parts:
        off = len(verts)
        verts.extend(v)
        faces.extend([[i + off for i in face] for face in f])
        fm.extend(m)
    return verts, faces, fm


# --------------------------------------------------------------------------
# Lifting surfaces
# --------------------------------------------------------------------------


def naca_half_thickness(f, tc):
    f = min(max(f, 0.0), 1.0)
    return 5 * tc * (0.2969 * math.sqrt(f) - 0.1260 * f - 0.3516 * f * f
                     + 0.2843 * f ** 3 - 0.1036 * f ** 4)


def surface(le0, te0, le1, te1, normal0, normal1, tc, f_range=(0.0, 1.0),
            s_range=(0.0, 1.0), camber=0.0, nf=18, ns=10, tip_round=False):
    """Loft a thin aerofoil surface between a root chord (le0->te0) and a tip
    chord (le1->te1), station frame. normal* is the thickness direction.
    Only the part with chord fraction in f_range and span fraction in
    s_range is built (control surfaces, LEFs)."""
    le0, te0, le1, te1 = map(Vector, (le0, te0, le1, te1))
    n0, n1 = Vector(normal0).normalized(), Vector(normal1).normalized()
    f0, f1 = f_range
    rings = []
    for si in range(ns + 1):
        s = lerp(s_range[0], s_range[1], si / ns)
        le, te = le0.lerp(le1, s), te0.lerp(te1, s)
        nrm = n0.lerp(n1, s).normalized()
        chord = (te - le).length
        ring = []
        # cosine spacing over the chord range
        fs = [lerp(f0, f1, 0.5 - 0.5 * math.cos(math.pi * k / nf))
              for k in range(nf + 1)]
        for f in reversed(fs):  # upper, TE -> LE
            t = naca_half_thickness(f, tc) * chord
            cz = camber * 4 * f * (1 - f) * chord
            ring.append(tuple(le + (te - le) * f + nrm * (cz + t)))
        for f in fs:  # lower, LE -> TE
            t = naca_half_thickness(f, tc) * chord
            cz = camber * 4 * f * (1 - f) * chord
            ring.append(tuple(le + (te - le) * f + nrm * (cz - t)))
        rings.append(ring)
    return loft(rings, close_start=True, close_end=True,
                ring_mats=lambda i, j: 0, cap_mats=(0, 0))


def wing_chords():
    """Root (centreline) and tip chords of the right wing, station frame."""
    tan = math.tan(LE_SWEEP)
    le0 = (X_LE0, 0.0, Z_WING)
    te0 = (X_TE, 0.0, Z_WING)
    le1 = (X_LE0 + HALF_SPAN * tan, HALF_SPAN, Z_WING)
    te1 = (le1[0] + TIP_CHORD, HALF_SPAN, Z_WING)
    return le0, te0, le1, te1


def mirror_y(part):
    v, f, m = part
    return ([(p[0], -p[1], p[2]) for p in v], [list(reversed(x)) for x in f], m)


# --------------------------------------------------------------------------
# Rig: pivots and hinge axes of moving parts (glTF frame), written to JSON.
# --------------------------------------------------------------------------

RIG = {}


def to_gltf(p):
    m = to_model(p)
    return [round(m.x, 4), round(m.z, 4), round(-m.y, 4)]


def set_pivot(ob, pivot, axis_from, axis_to, kind, limits):
    """Move the object origin to the hinge, record its axis."""
    piv = to_model(pivot)
    me = ob.data
    me.transform(Matrix.Translation(-piv))
    ob.location = piv
    a = (to_model(axis_to) - to_model(axis_from)).normalized()
    RIG[ob.name] = {
        "kind": kind,
        "pivot_gltf": to_gltf(pivot),
        "axis_gltf": [round(a.x, 4), round(a.z, 4), round(-a.y, 4)],
        "limits_deg": limits,
    }


# --------------------------------------------------------------------------
# Parts
# --------------------------------------------------------------------------


def fuselage_stations():
    xs = []
    x = 0.006
    while x < 14.3:
        xs.append(x)
        step = 0.04 if x < 0.4 else (0.10 if x < 2.0 else 0.15)
        x += step
    xs.append(14.3)
    return xs


def build_fuselage(root):
    xs = fuselage_stations()
    rings = []
    for x in xs:
        rings.append([(x, y, z) for (y, z) in fuselage_section(x)])

    # paint: 0 light, 1 dark spine, 2 anti-glare, 3 radome
    def mat(i, j):
        x = xs[i]
        th = ANGLES[j]
        s = math.sin(th)
        if x < 1.55:
            return 3
        if 1.55 <= x < 2.75 and s > 0.55:
            return 2
        if 6.0 <= x < 13.8 and s > 0.62:
            return 1
        return 0

    v, f, m = loft(rings, ring_mats=mat, close_end=True, cap_mats=(0, 0))
    # nose apex
    apex = len(v)
    v.append((0.0, 0.0, F_MID(0.0)))
    for j in range(RING_N):
        f.append([apex, (j + 1) % RING_N, j])
        m.append(3)
    ob = new_object("fuselage", root)
    build_mesh(ob, v, f, m, ["paint_light", "paint_dark", "antiglare",
                             "radome"], smooth_angle=50)
    # Seam between radome and fuselage gets a crisp normal break.
    return ob


def canopy_params(x):
    top = pchip([(2.62, 0.30), (2.9, 0.50), (3.3, 0.72), (3.8, 0.90),
                 (4.4, 0.99), (5.0, 0.99), (5.6, 0.92), (6.1, 0.82),
                 (6.5, 0.74)])(x)
    sill = F_TOP(x) - 0.05
    w = body_halfwidth_at(x, sill) * 0.97
    return top, sill, w


def build_canopy(root):
    xs = [2.66 + i * (6.45 - 2.66) / 40 for i in range(41)]
    rings = []
    n_arc = 28
    for x in xs:
        top, sill, w = canopy_params(x)
        h = max(top - sill, 0.01)
        ring = []
        for k in range(n_arc + 1):
            ph = math.pi * k / n_arc  # 0 = right sill
            c, s = math.cos(ph), math.sin(ph)
            # rounded bubble, slightly boxy at the shoulders
            yy = math.copysign(abs(c) ** 0.85, c) * w
            zz = sill + h * s ** 0.9
            ring.append((x, yy, zz))
        ring.append((x, -w * 0.5, sill - 0.08))
        ring.append((x, w * 0.5, sill - 0.08))
        rings.append(ring)
    v, f, m = loft(rings, close_start=True, close_end=True)
    ob = new_object("canopy", root)
    build_mesh(ob, v, f, m, ["canopy"])
    # Canopy aft bow (frame) and the fixed fairing behind the glass.
    bow_x = 6.05
    top, sill, w = canopy_params(bow_x)
    h = top - sill
    rings = []
    for dx in (-0.03, 0.03):
        ring = []
        for k in range(n_arc + 1):
            ph = math.pi * k / n_arc
            c, s = math.cos(ph), math.sin(ph)
            yy = math.copysign(abs(c) ** 0.85, c) * (w + 0.012)
            zz = sill + (h + 0.012) * s ** 0.9
            ring.append((bow_x + dx, yy, zz))
        rings.append(ring)
    v, f, m = loft(rings, closed_ring=False)
    ob2 = new_object("canopy_bow", root)
    build_mesh(ob2, v, f, m, ["canopy_frame"])
    return ob


def build_intake(root):
    """Ventral intake: lip, inner duct to a dark fan face, outer fairing."""
    n = 48

    def shape(x, grow):
        # mouth: D-shaped, flatter on top, superellipse
        w = 0.49 + grow * 0.06
        top = -0.56 + grow * 0.04
        bot = -1.06 + grow * 0.03
        zc = 0.5 * (top + bot)
        hh = 0.5 * (top - bot)
        pts = []
        for k in range(n):
            ph = 2 * math.pi * k / n
            c, s = math.cos(ph), math.sin(ph)
            e = 2.6 if s > 0 else 2.2
            r = _superellipse_r(c, s, w, hh, e)
            pts.append((r * c, zc + r * s))
        return pts

    def ring(x, inset, grow, slant=True):
        pts = shape(x, grow)
        out = []
        zc = sum(p[1] for p in pts) / len(pts)
        for y, z in pts:
            # inset toward the section centre
            yy = y * (1 - inset / 0.5)
            zz = zc + (z - zc) * (1 - inset / 0.25)
            # lower lip sits aft of the upper lip
            xx = x + (0.16 * (-(zz + 0.56) / 0.5) if slant else 0.0)
            out.append((xx, yy, zz))
        return out

    rings = [
        ring(5.55, 0.05, 0.0),
        ring(5.10, 0.05, 0.0),
        ring(4.60, 0.045, 0.0),
        ring(4.38, 0.035, 0.0),
        ring(4.33, 0.018, 0.0),
        ring(4.335, 0.0, 0.0),
        ring(4.40, -0.012, 0.0),
        ring(4.60, -0.02, 0.15),
        ring(5.10, -0.02, 0.5),
        ring(5.80, -0.02, 0.85),
        ring(6.60, -0.02, 1.0, slant=False),
    ]

    def mat(i, j):
        return 1 if i < 4 else 0

    v, f, m = loft(rings, close_start=True, close_end=False, ring_mats=mat,
                   cap_mats=(2, 0))
    ob = new_object("intake", root)
    build_mesh(ob, v, f, m, ["paint_light", "intake_inner", "fan_face"],
               smooth_angle=60)
    # Diverter: thin vertical plate joining the intake top to the forebody.
    v, f, m = surface((4.30, 0.0, -0.53), (5.6, 0.0, -0.53),
                      (4.42, 0.0, -0.66), (5.6, 0.0, -0.66),
                      (0, 1, 0), (0, 1, 0), 0.10, nf=8, ns=2)
    ob2 = new_object("intake_diverter", root)
    build_mesh(ob2, v, f, [0] * len(f), ["paint_light"], smooth_angle=40)
    return ob


def build_wing(root):
    le0, te0, le1, te1 = wing_chords()
    up = (0, 0, 1)
    y_root_exposed = 1.57
    s_exp = y_root_exposed / HALF_SPAN
    s_flap_out = 3.40 / HALF_SPAN
    common = dict(normal0=up, normal1=up, tc=0.04, camber=0.008)
    parts = {
        "wing_inner": surface(le0, te0, le1, te1, f_range=(0.0, 1.0),
                              s_range=(0.6 / HALF_SPAN, s_exp), ns=4,
                              **common),
        "wing_box": surface(le0, te0, le1, te1, f_range=(0.16, 0.78),
                            s_range=(s_exp, 1.0), ns=12, **common),
        "wing_te_outer": surface(le0, te0, le1, te1, f_range=(0.78, 1.0),
                                 s_range=(s_flap_out, 1.0), ns=6, **common),
    }
    objs = {}
    for side, sgn in (("r", 1), ("l", -1)):
        for name, part in parts.items():
            p = part if sgn > 0 else mirror_y(part)
            ob = new_object(f"{name}_{side}", root)
            build_mesh(ob, *p, ["paint_light"], smooth_angle=35)
        # Flaperon
        p = surface(le0, te0, le1, te1, f_range=(0.78, 1.0),
                    s_range=(s_exp, s_flap_out), ns=8, **common)
        if sgn < 0:
            p = mirror_y(p)
        ob = new_object(f"flaperon_{side}", root)
        build_mesh(ob, *p, ["paint_light"], smooth_angle=35)
        hinge0 = Vector(le0).lerp(Vector(te0), 0.78)
        hinge1 = Vector(le1).lerp(Vector(te1), 0.78)
        a = hinge0.lerp(hinge1, s_exp)
        b = hinge0.lerp(hinge1, s_flap_out)
        a.y *= sgn
        b.y *= sgn
        set_pivot(ob, a, a, b, "flaperon", [-21.5, 20.0])
        # Leading-edge flap
        p = surface(le0, te0, le1, te1, f_range=(0.0, 0.16),
                    s_range=(s_exp, 1.0), ns=12, **common)
        if sgn < 0:
            p = mirror_y(p)
        ob = new_object(f"lef_{side}", root)
        build_mesh(ob, *p, ["paint_light"], smooth_angle=35)
        h0 = Vector(le0).lerp(Vector(te0), 0.16)
        h1 = Vector(le1).lerp(Vector(te1), 0.16)
        a = h0.lerp(h1, s_exp)
        b = h0.lerp(h1, 1.0)
        a.y *= sgn
        b.y *= sgn
        # positive = leading edge down
        set_pivot(ob, a, b if sgn > 0 else a, a if sgn > 0 else b, "lef",
                  [-2.0, 25.0])
        objs[side] = ob
    return objs


def build_htail(root):
    tan = math.tan(LE_SWEEP)
    y0, y1 = 1.05, 2.79  # tip at 5.58 m span
    anh = math.radians(10.0)
    z0 = -0.10
    x_le_root = 12.60 - (1.29 - y0) * tan
    x_te = 14.64

    def p(x, y):
        return (x, y, z0 - (y - y0) * math.tan(anh))

    le0, te0 = p(x_le_root, y0), p(x_te, y0)
    le1, te1 = p(x_le_root + (y1 - y0) * tan, y1), p(x_te, y1)
    nrm = (0, math.sin(anh), math.cos(anh))
    for side, sgn in (("r", 1), ("l", -1)):
        part = surface(le0, te0, le1, te1, nrm, nrm, 0.045, nf=16, ns=8)
        if sgn < 0:
            part = mirror_y(part)
        ob = new_object(f"stabilator_{side}", root)
        build_mesh(ob, *part, ["paint_light"], smooth_angle=35)
        a = Vector(p(13.45, y0))
        b = Vector(p(13.45, y1))
        a.y *= sgn
        b.y *= sgn
        # positive = trailing edge down (nose-up command is negative)
        set_pivot(ob, a, b if sgn > 0 else a, a if sgn > 0 else b,
                  "stabilator", [-25.0, 25.0])


def build_fin(root):
    """Vertical tail: fin, rudder, dorsal fillet and base fairing."""
    side = (0, 1, 0)
    z_root, z_tip = 0.55, 3.32
    le_slope = 2.42 / 2.14  # dx/dz, ~47.5 deg sweep
    te_slope = 1.05 / 2.14
    x_le = lambda z: 11.75 + (z - 1.18) * le_slope
    x_te = lambda z: 14.42 + (z - 1.18) * te_slope
    le0, te0 = (x_le(z_root), 0, z_root), (x_te(z_root), 0, z_root)
    le1, te1 = (x_le(z_tip), 0, z_tip), (x_te(z_tip), 0, z_tip)
    s_r0 = (1.30 - z_root) / (z_tip - z_root)
    s_r1 = (3.05 - z_root) / (z_tip - z_root)
    tc = 0.05
    pieces = [
        ("fin", (0.0, 1.0), (0.0, s_r0)),
        ("fin_box", (0.0, 0.70), (s_r0, s_r1)),
        ("fin_tip", (0.0, 1.0), (s_r1, 1.0)),
    ]
    for name, fr, sr in pieces:
        part = surface(le0, te0, le1, te1, side, side, tc, f_range=fr,
                       s_range=sr, nf=16, ns=8)
        ob = new_object(name, root)
        build_mesh(ob, *part, ["paint_light"], smooth_angle=35)
    part = surface(le0, te0, le1, te1, side, side, tc, f_range=(0.70, 1.0),
                   s_range=(s_r0, s_r1), nf=10, ns=8)
    ob = new_object("rudder", root)
    build_mesh(ob, *part, ["paint_light"], smooth_angle=35)
    h0 = Vector(le0).lerp(Vector(te0), 0.70)
    h1 = Vector(le1).lerp(Vector(te1), 0.70)
    a, b = h0.lerp(h1, s_r0), h0.lerp(h1, s_r1)
    # positive = trailing edge left (nose left), right-hand rule about +up
    set_pivot(ob, a, a, b, "rudder", [-30.0, 30.0])

    # Dorsal fillet from the spine into the fin leading edge.
    rings = []
    xs = [9.9 + i * 0.12 for i in range(17)] + [12.2]
    for x in xs:
        base = F_TOP(x) - 0.06
        t = smoothstep(9.9, 11.9, x)
        h = 0.04 + t * (1.25 - base)
        hw = 0.05 + 0.13 * t
        ring = []
        for k in range(17):
            ph = math.pi * k / 16
            ring.append((x, hw * math.cos(ph), base + h * math.sin(ph) ** 0.6))
        rings.append(ring)
    v, f, m = loft(rings, closed_ring=False, close_start=False)
    ob = new_object("dorsal_fairing", root)
    build_mesh(ob, v, f, m, ["paint_light"], smooth_angle=50)

    # Fin base fairing (brake-chute housing).
    rings = []
    for i in range(15):
        x = 11.85 + i * (14.80 - 11.85) / 14
        base = F_TOP(min(x, 14.3)) - 0.05
        top = 1.22 - 0.06 * smoothstep(14.4, 14.8, x)
        hw = 0.15 * (1 - 0.35 * smoothstep(14.3, 14.8, x))
        ring = []
        for k in range(17):
            ph = math.pi * k / 16
            c, s = math.cos(ph), math.sin(ph)
            ring.append((x, hw * math.copysign(abs(c) ** 0.6, c),
                         base + (top - base) * s ** 0.5))
        rings.append(ring)
    v, f, m = loft(rings, closed_ring=False, close_end=True)
    ob = new_object("chute_fairing", root)
    build_mesh(ob, v, f, m, ["paint_light"], smooth_angle=45)


def build_ventrals(root):
    cant = math.radians(15.0)
    for side, sgn in (("r", 1), ("l", -1)):
        y = 0.58 * sgn
        out = Vector((0, math.sin(cant) * sgn, -math.cos(cant)))
        r0 = Vector((10.81, y, -0.98))
        r1 = Vector((12.24, y, -0.98))
        tip = 0.46
        le1 = Vector((11.40, y, -0.98)) + out * tip
        te1 = Vector((12.20, y, -0.98)) + out * tip
        nrm = Vector((0, math.cos(cant), math.sin(cant) * sgn))
        part = surface(r0, r1, le1, te1, nrm, nrm, 0.06, nf=10, ns=4)
        ob = new_object(f"ventral_fin_{side}", root)
        build_mesh(ob, *part, ["paint_light"], smooth_angle=35)


def build_nozzle(root):
    x0 = 14.25
    # outer: tapered petals
    prof_out = [(0.0, 0.56), (0.25, 0.55), (0.55, 0.52), (0.91, 0.47)]
    n = 60
    rings = []
    for t, r in prof_out:
        ring = []
        for k in range(n):
            ph = 2 * math.pi * k / n
            ripple = 1.0 + 0.012 * math.cos(15 * ph) * min(1.0, t / 0.4)
            ring.append((x0 + t, r * ripple * math.cos(ph),
                         r * ripple * math.sin(ph)))
        rings.append(ring)
    # inner wall back into the jet pipe
    for t, r in [(0.90, 0.44), (0.70, 0.42), (0.30, 0.40)]:
        ring = [(x0 + t, r * math.cos(2 * math.pi * k / n),
                 r * math.sin(2 * math.pi * k / n)) for k in range(n)]
        rings.append(ring)

    def mat(i, j):
        return 0 if i < 3 else 1

    v, f, m = loft(rings, close_end=True, ring_mats=mat, cap_mats=(0, 1))
    ob = new_object("nozzle", root)
    build_mesh(ob, v, f, m, ["nozzle", "nozzle_inner"], smooth_angle=40)
    # flameholder / turbine cone
    v, f, m = lathe([(0.0, 0.25), (0.25, 0.18), (0.45, 0.0)],
                    (x0 + 0.30, 0, 0), (1, 0, 0), n=24, close_end=False)
    ob = new_object("tail_cone", root)
    build_mesh(ob, v, f, m, ["nozzle_inner"])


def build_speedbrakes(root):
    """Clamshell speed brakes either side of the nozzle, closed."""
    for side, sgn in (("r", 1), ("l", -1)):
        for half, zs in (("upper", 1), ("lower", -1)):
            x0, x1 = 13.95, 14.75
            y0, y1 = 0.60, 1.00
            z = -0.10 + zs * 0.06
            verts = []
            faces = []
            # thin wedge plate
            for (x, t) in ((x0, 0.05), (x1, 0.008)):
                for y in (y0, y1):
                    verts.append((x, y * sgn, z + zs * t))
                    verts.append((x, y * sgn, z))
            faces = [[0, 2, 6, 4], [1, 5, 7, 3], [0, 1, 3, 2], [4, 6, 7, 5],
                     [0, 4, 5, 1], [2, 3, 7, 6]]
            ob = new_object(f"speedbrake_{half}_{side}", root)
            build_mesh(ob, verts, faces, [0] * 6, ["paint_light"],
                       smooth_angle=20)
            a = (x0, y0 * sgn, z)
            b = (x0, y1 * sgn, z)
            set_pivot(ob, a, a if zs * sgn > 0 else b,
                      b if zs * sgn > 0 else a, "speedbrake", [0.0, 60.0])


def build_pitot(root):
    v, f, m = lathe([(-0.80, 0.0), (-0.78, 0.012), (-0.30, 0.016),
                     (-0.05, 0.03), (0.05, 0.03)],
                    (0, 0, F_MID(0.0)), (1, 0, 0), n=12, close_start=False)
    ob = new_object("pitot", root)
    build_mesh(ob, v, f, m, ["pitot"])


def missile(cx, cy, cz, length=3.65, d=0.178, name="missile", root=None):
    r = d / 2
    prof = [(0.0, 0.0), (0.06, r * 0.45), (0.18, r * 0.80), (0.35, r * 0.97),
            (0.50, r), (length - 0.05, r), (length, r * 0.85)]
    body = lathe(prof, (cx, cy, cz), (1, 0, 0), n=20, close_start=False)
    fins = []
    for k in range(4):
        ang = math.pi / 4 + k * math.pi / 2
        dirv = Vector((0, math.cos(ang), math.sin(ang)))
        nrm = Vector((0, -math.sin(ang), math.cos(ang)))
        base = Vector((cx, cy, cz))
        for (xr0, xr1, xt0, xt1, span) in ((1.35, 1.75, 1.60, 1.75, 0.12),
                                            (3.25, 3.62, 3.45, 3.62, 0.15)):
            le0 = base + Vector((xr0, 0, 0)) + dirv * r * 0.9
            te0 = base + Vector((xr1, 0, 0)) + dirv * r * 0.9
            le1 = base + Vector((xt0, 0, 0)) + dirv * (r + span)
            te1 = base + Vector((xt1, 0, 0)) + dirv * (r + span)
            fins.append(surface(le0, te0, le1, te1, nrm, nrm, 0.06, nf=4,
                                ns=1))
    v, f, m = merge(body, *fins)
    ob = new_object(name, root)
    build_mesh(ob, v, f, [0] * len(f), ["missile"], smooth_angle=40)
    return ob


def build_tip_stations(root):
    le0, te0, le1, te1 = wing_chords()
    for side, sgn in (("r", 1), ("l", -1)):
        y = (HALF_SPAN + 0.07) * sgn
        z = Z_WING
        # launcher rail
        verts, faces = [], []
        x0, x1 = le1[0] - 0.35, te1[0] + 0.05
        for x in (x0, x1):
            for dy in (-0.04, 0.04):
                for dz in (0.05, -0.10):
                    verts.append((x, y + dy, z + dz))
        faces = [[0, 1, 3, 2], [4, 6, 7, 5], [0, 4, 5, 1], [2, 3, 7, 6],
                 [0, 2, 6, 4], [1, 5, 7, 3]]
        ob = new_object(f"launcher_{side}", root)
        build_mesh(ob, verts, faces, [0] * 6, ["paint_light"],
                   smooth_angle=20)
        missile(le1[0] - 1.55, y, z - 0.19, name=f"aim120_tip_{side}",
                root=root)
        # nav light on the launcher nose
        v, f, m = lathe([(0.0, 0.0), (0.03, 0.025), (0.07, 0.025)],
                        (x0 - 0.05, y, z), (1, 0, 0), n=10,
                        close_start=False)
        ob = new_object(f"nav_light_{side}", root)
        build_mesh(ob, v, f, m,
                   ["light_green" if sgn > 0 else "light_red"])


def wheel(name, centre, width, r_tyre, r_hub, root):
    cx, cy, cz = centre
    hw = width / 2
    prof = []
    k = 10
    for i in range(k + 1):
        a = -math.pi / 2 + math.pi * i / k
        prof.append((hw * math.sin(a) * 0.95,
                     r_tyre - hw * 0.55 + hw * 0.55 * math.cos(a)))
    tyre = lathe([(t, r) for t, r in prof], (cx, cy, cz), (0, 1, 0), n=36,
                 close_start=False, close_end=False)
    hub = lathe([(-hw * 0.8, 0.0), (-hw * 0.8, r_hub), (hw * 0.8, r_hub),
                 (hw * 0.8, 0.0)], (cx, cy, cz), (0, 1, 0), n=24,
                close_start=False, close_end=False, mat=1)
    v, f, m = merge(tyre, hub)
    ob = new_object(name, root)
    build_mesh(ob, v, f, m, ["tyre", "gear_white"], smooth_angle=50)
    return ob


def strut(name, top, bottom, r, root, mat="gear_white"):
    top, bottom = Vector(top), Vector(bottom)
    axis = bottom - top
    v, f, m = lathe([(0.0, r), (axis.length, r)], top, axis, n=14)
    ob = new_object(name, root)
    build_mesh(ob, v, f, m, [mat], smooth_angle=50)
    return ob


def build_gear(root):
    # Nose gear on the intake underside.
    r_nose = 0.23  # 18 x 5.5 tyre
    zc = Z_GROUND + r_nose
    strut("nose_strut", (NOSE_X, 0, -0.98), (NOSE_X, 0, zc + 0.12), 0.055,
          root)
    strut("nose_oleo", (NOSE_X, 0, zc + 0.30), (NOSE_X + 0.05, 0, zc), 0.035,
          root, mat="chrome")
    strut("nose_fork_r", (NOSE_X + 0.05, 0.10, zc + 0.18),
          (NOSE_X + 0.05, 0.10, zc), 0.02, root)
    strut("nose_fork_l", (NOSE_X + 0.05, -0.10, zc + 0.18),
          (NOSE_X + 0.05, -0.10, zc), 0.02, root)
    wheel("nose_wheel", (NOSE_X + 0.05, 0, zc), 0.14, r_nose, 0.11, root)
    # Main gear.
    r_main = 0.35  # 27.75 x 8.75 tyre
    zc = Z_GROUND + r_main
    for side, sgn in (("r", 1), ("l", -1)):
        top = (MAIN_X - 0.15, 0.70 * sgn, -0.92)
        hub = (MAIN_X, (MAIN_Y - 0.16) * sgn, zc)
        strut(f"main_strut_{side}", top, hub, 0.07, root)
        strut(f"main_brace_{side}", (MAIN_X + 0.45, 0.62 * sgn, -0.92),
              (MAIN_X + 0.02, (MAIN_Y - 0.22) * sgn, zc + 0.35), 0.035, root)
        strut(f"main_axle_{side}", hub, (MAIN_X, (MAIN_Y + 0.02) * sgn, zc),
              0.04, root, mat="chrome")
        wheel(f"main_wheel_{side}", (MAIN_X, MAIN_Y * sgn, zc), 0.22, r_main,
              0.18, root)
        # Main gear door, hanging open.
        verts = [(MAIN_X - 0.55, 0.62 * sgn, -0.96),
                 (MAIN_X + 0.55, 0.62 * sgn, -0.96),
                 (MAIN_X + 0.55, 0.66 * sgn, -1.42),
                 (MAIN_X - 0.55, 0.66 * sgn, -1.42)]
        verts += [(x, y + 0.015 * sgn, z) for (x, y, z) in verts]
        faces = [[0, 1, 2, 3], [7, 6, 5, 4], [0, 4, 5, 1], [1, 5, 6, 2],
                 [2, 6, 7, 3], [3, 7, 4, 0]]
        ob = new_object(f"main_door_{side}", root)
        build_mesh(ob, verts, faces, [0] * 6, ["paint_light"],
                   smooth_angle=20)
        # Wheel well (dark recess plate) is implied by the belly; skip.
    # Nose gear doors.
    for side, sgn in (("r", 1), ("l", -1)):
        verts = [(NOSE_X - 0.35, 0.14 * sgn, -1.02),
                 (NOSE_X + 0.25, 0.14 * sgn, -1.02),
                 (NOSE_X + 0.25, 0.17 * sgn, -1.32),
                 (NOSE_X - 0.35, 0.17 * sgn, -1.32)]
        verts += [(x, y + 0.012 * sgn, z) for (x, y, z) in verts]
        faces = [[0, 1, 2, 3], [7, 6, 5, 4], [0, 4, 5, 1], [1, 5, 6, 2],
                 [2, 6, 7, 3], [3, 7, 4, 0]]
        ob = new_object(f"nose_door_{side}", root)
        build_mesh(ob, verts, faces, [0] * 6, ["gear_white"],
                   smooth_angle=20)


# --------------------------------------------------------------------------
# Scene, renders, export
# --------------------------------------------------------------------------


def reset_scene():
    bpy.ops.wm.read_factory_settings(use_empty=True)
    MATS.clear()
    RIG.clear()


def build():
    reset_scene()
    make_materials()
    root = bpy.data.objects.new("f16c", None)
    bpy.context.scene.collection.objects.link(root)
    build_fuselage(root)
    build_canopy(root)
    build_intake(root)
    build_wing(root)
    build_htail(root)
    build_fin(root)
    build_ventrals(root)
    build_nozzle(root)
    build_speedbrakes(root)
    build_pitot(root)
    build_tip_stations(root)
    build_gear(root)
    return root


def stats():
    tris = 0
    for ob in bpy.data.objects:
        if ob.type == "MESH":
            tris += sum(len(p.vertices) - 2 for p in ob.data.polygons)
    return tris


def setup_world(scene, sun_elev=35.0, sun_az=150.0):
    world = bpy.data.worlds.new("sky")
    scene.world = world
    world.use_nodes = True
    nt = world.node_tree
    bg = nt.nodes["Background"]
    sky = nt.nodes.new("ShaderNodeTexSky")
    try:
        sky.sky_type = "NISHITA"
    except TypeError:
        pass
    for attr, val in (("sun_elevation", math.radians(sun_elev)),
                      ("sun_rotation", math.radians(sun_az))):
        if hasattr(sky, attr):
            setattr(sky, attr, val)
    nt.links.new(sky.outputs[0], bg.inputs[0])
    bg.inputs[1].default_value = 0.25
    print(f"render: sky type {getattr(sky, 'sky_type', '?')}")
    # ground
    bpy.ops.mesh.primitive_plane_add(size=400, location=(0, 0, Z_GROUND - Z_CG))
    g = bpy.context.active_object
    g.name = "ground"
    gm = bpy.data.materials.new("concrete")
    gm.use_nodes = True
    b = gm.node_tree.nodes["Principled BSDF"]
    b.inputs["Base Color"].default_value = (0.30, 0.29, 0.27, 1)
    b.inputs["Roughness"].default_value = 0.9
    g.data.materials.append(gm)
    # sun lamp to match the sky
    sun = bpy.data.lights.new("sun", "SUN")
    sun.energy = 3.0
    sun.angle = math.radians(0.6)
    so = bpy.data.objects.new("sun", sun)
    scene.collection.objects.link(so)
    so.rotation_euler = (math.radians(90 - sun_elev), 0,
                         math.radians(sun_az + 90))


VIEWS = {
    # name: (camera location in model frame, target, lens mm or ortho scale)
    "front34": ((-11.0, -14.0, 3.2), (0.0, -1.0, -0.4), 50),
    "rear34": ((10.5, 14.0, 4.5), (0.0, 0.5, -0.2), 50),
    "side": ((-24.0, -0.3, 0.6), (90.0, 0.0, -90.0), ("ORTHO", 17.0)),
    "top": ((0.0, -0.3, 30.0), (0.0, 0.0, -90.0), ("ORTHO", 17.0)),
    "front": ((0.0, -30.0, 0.4), (90.0, 0.0, 0.0), ("ORTHO", 11.0)),
    "low": ((-6.0, -11.0, -1.4), (0.0, 0.0, -0.4), 35),
    "cockpit": ((-3.2, -9.5, 2.0), (0.0, -3.4, 0.6), 60),
    "above": ((-9.0, -6.0, 9.0), (0.0, 0.3, -0.3), 40),
    "intake": ((-2.5, -9.0, -1.3), (0.0, -4.2, -1.0), 50),
}


def render(out_dir, samples, res, gpu, views):
    scene = bpy.context.scene
    scene.render.engine = "CYCLES"
    scene.cycles.samples = samples
    scene.cycles.use_denoising = True
    if gpu:
        prefs = bpy.context.preferences.addons["cycles"].preferences
        for backend in ("OPTIX", "CUDA", "HIP", "ONEAPI"):
            try:
                prefs.compute_device_type = backend
                prefs.get_devices()
                if any(d.type == backend for d in prefs.devices):
                    for d in prefs.devices:
                        d.use = d.type == backend
                    scene.cycles.device = "GPU"
                    print(f"render: using {backend}")
                    break
            except TypeError:
                continue
    w, h = res
    scene.render.resolution_x, scene.render.resolution_y = w, h
    scene.render.resolution_percentage = 100
    scene.view_settings.view_transform = "AgX"
    scene.view_settings.exposure = -1.0
    setup_world(scene)
    cam = bpy.data.cameras.new("cam")
    co = bpy.data.objects.new("cam", cam)
    scene.collection.objects.link(co)
    scene.camera = co
    for name in views:
        loc, tgt, lens = VIEWS[name]
        co.location = loc
        if isinstance(lens, tuple):  # orthographic: tgt is an Euler (deg)
            co.rotation_euler = [math.radians(a) for a in tgt]
        else:
            d = Vector(tgt) - Vector(loc)
            co.rotation_euler = d.to_track_quat("-Z", "Y").to_euler()
        if isinstance(lens, tuple):
            cam.type = "ORTHO"
            cam.ortho_scale = lens[1]
        else:
            cam.type = "PERSP"
            cam.lens = lens
        cam.clip_start, cam.clip_end = 0.1, 1000
        scene.render.filepath = os.path.join(out_dir, f"{name}.png")
        bpy.ops.render.render(write_still=True)
        print(f"render: wrote {scene.render.filepath}")


def export(out_dir):
    os.makedirs(out_dir, exist_ok=True)
    glb = os.path.join(out_dir, "f16c.glb")
    bpy.ops.export_scene.gltf(filepath=glb, export_format="GLB",
                              export_apply=True, export_yup=True)
    rig = {
        "model": "f16c.glb",
        "frame": "glTF: +Y up, nose toward +Z, origin at FM reference CG "
                 "(0.35 MAC). FM body axes (x fwd, y right, z down) = "
                 "(gz, -gx, -gy).",
        "length_m": 15.09,
        "x_cg_station_m": round(X_CG, 4),
        "ground_contact_y_gltf": round(Z_GROUND - Z_CG, 4),
        "parts": RIG,
    }
    with open(os.path.join(out_dir, "f16c_rig.json"), "w") as fh:
        json.dump(rig, fh, indent=2, sort_keys=True)
    bpy.ops.wm.save_as_mainfile(filepath=os.path.join(out_dir, "f16c.blend"))
    return glb


def parse_args(argv):
    if "--" in argv:
        argv = argv[argv.index("--") + 1:]
    elif argv and argv[0].endswith(".py"):
        argv = argv[1:]
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--out", default="build/f16")
    ap.add_argument("--render", action="store_true")
    ap.add_argument("--views", default=",".join(VIEWS))
    ap.add_argument("--samples", type=int, default=64)
    ap.add_argument("--res", default="1600x900")
    ap.add_argument("--gpu", action="store_true")
    return ap.parse_args(argv)


def main():
    args = parse_args(sys.argv[1:] if bpy.app.background else [])
    build()
    out = os.path.abspath(args.out)
    glb = export(out)
    print(f"model: {stats()} triangles, wrote {glb}")
    print(f"model: CG station {X_CG:.3f} m, MAC {MAC:.3f} m, root chord "
          f"{ROOT_CHORD:.3f} m")
    if args.render:
        w, h = (int(v) for v in args.res.split("x"))
        render(out, args.samples, (w, h), args.gpu,
               [v for v in args.views.split(",") if v])


if __name__ == "__main__":
    main()
