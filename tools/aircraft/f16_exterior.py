"""Build an original F-16C Block 50/52 exterior in Blender.

Run headless (Blender 4.2 or newer):

    blender -b --python-exit-code 1 -P tools/aircraft/f16_exterior.py -- \
        --out build/f16 [--render] [--samples 128] [--gpu] [--res 2560x1440]

or with the bpy wheel: python tools/aircraft/f16_exterior.py --out build/f16

The airframe is ONE quad control cage for Catmull-Clark subdivision: the
fuselage is a stack of rings with named feature lines (top, canopy sill, LEX /
wing junction upper and lower edge, intake corner, bottom); the wing, the fin
and the intake duct grow out of ring vertices, so wing-body, fin-body and
intake are watertight with continuous edge flow. Wing and fin columns run
along the hinge lines, so flaperons, leading-edge flaps and the rudder are cut
along edge loops.

Everything is generated from numbers in this file. Sources (see README.md):
NASA TP-1538 (figure 2 three-view, table I), published F-16 planform data,
NACA 64A-series ordinates, public-domain USAF photographs for cross-sections,
and data/fm/estimated/f16_gear.csv. Nothing comes from another simulator or
from someone else's 3D model.

Frames
  Station frame (all numbers below): x aft from the radome tip (m), y to the
  pilot's right, z up from the engine thrust line.
  Model frame (Blender): origin at the FM reference CG (0.35 MAC), +Z up,
  nose toward -Y, pilot's right toward -X. Exported glTF: +Y up, nose toward
  +Z. FM body axes (x fwd, y right, z down) = (gz, -gx, -gy).
"""

import argparse
import json
import math
import os
import sys

import bpy  # noqa: I001 (bpy must load before bmesh in the pip module)
import bmesh
from mathutils import Matrix, Vector

# ==========================================================================
# Reference geometry (station frame, metres)
# ==========================================================================
# The TP-1538 three-view is drawn at one scale for all views (85 px/m at
# 300 dpi: 9.45 m over the tip missiles, 15.09 m over the nose probe), which
# puts the radome tip 0.71 m behind the probe tip and the nozzle exit 14.35 m
# behind the radome tip.
LEN_RADOME_TO_NOZZLE = 14.35
X_FUS_END = 13.53  # fuselage / nozzle joint

SPAN = 9.144  # TP-1538 table I
WING_AREA = 27.87
TAPER = 0.2275
LE_SWEEP = math.radians(40.0)
TAN_LE = math.tan(LE_SWEEP)
ROOT_CHORD = 2.0 * WING_AREA / (SPAN * (1.0 + TAPER))  # 4.966 at centreline
TIP_CHORD = ROOT_CHORD * TAPER
HALF_SPAN = SPAN / 2.0
X_LEXJ, Y_LEXJ = 7.09, 1.52  # where the LEX meets the wing leading edge
X_LE0 = X_LEXJ - Y_LEXJ * TAN_LE
X_TE = X_LE0 + ROOT_CHORD  # straight trailing edge
MAC = (2.0 / 3.0) * ROOT_CHORD * (1 + TAPER + TAPER**2) / (1 + TAPER)
Y_MAC = (SPAN / 6.0) * (1 + 2 * TAPER) / (1 + TAPER)
X_CG = X_LE0 + Y_MAC * TAN_LE + 0.35 * MAC
Z_CG = -0.15  # FM reference CG below the thrust line
Z_WING = -0.17
WING_TC = 0.04  # NACA 64A204
WING_TWIST_TIP = math.radians(-3.0)

# Vertical tail (published: 54.75 ft^2, AR 1.294, taper 0.437, 47.5 deg LE).
FIN_Z0, FIN_Z1 = 0.57, 3.136  # theoretical root on the spine, tip
FIN_XLE0, FIN_LE_SLOPE = 10.61, math.tan(math.radians(47.5))
FIN_CR, FIN_CT = 2.76, 1.207
FIN_BASE_Z = 1.10  # top of the fin base fairing, where the thin fin starts

# Gear stations from data/fm/estimated/f16_gear.csv (body axes at the CG).
MAIN_Y = 1.18
# Side photographs (2-point fit on radome tip and nozzle) put the wheels at
# these stations and show the jet standing 2.2 deg nose-up, so the contact
# points are not level in body axes. f16_gear.csv is still an estimate.
NOSE_X, MAIN_X = 4.68, 9.08
Z_CONTACT_MAIN, Z_CONTACT_NOSE = -2.13, -2.30
# static ground attitude from the two contact heights (side photo: 2.2 deg)
GROUND_PITCH = math.atan2(Z_CONTACT_MAIN - Z_CONTACT_NOSE, MAIN_X - NOSE_X)

X_LIP = 3.70  # intake upper lip (side photo: 0.4 m ahead of the sketch)
X_DIV = 4.45  # aft end of the boundary-layer diverter slot
DIV_GAP = 0.08  # slot height between forebody belly and splitter plate
X_CAN0, X_CAN1 = 2.62, 5.85  # transparency, first and last ring
X_BOW = (5.33, 5.43)  # canopy aft bow
X_RADOME = 1.42


def to_model(p):
    return Vector((-p[1], p[0] - X_CG, p[2] - Z_CG))


# ==========================================================================
# Maths helpers
# ==========================================================================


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


def lerp2(a, b, t):
    return (a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t)


def smoothstep(a, b, x):
    t = min(1.0, max(0.0, (x - a) / (b - a)))
    return t * t * (3 - 2 * t)


def bisect(f, lo, hi, n=50):
    flo = f(lo)
    for _ in range(n):
        mid = 0.5 * (lo + hi)
        fm = f(mid)
        if (fm > 0) == (flo > 0):
            lo, flo = mid, fm
        else:
            hi = mid
    return 0.5 * (lo + hi)


def conic(pa, pb, k, w, n=24):
    """Rational quadratic from pa to pb with control point k and weight w."""
    out = []
    for i in range(n + 1):
        t = i / n
        b0, b1, b2 = (1 - t) ** 2, 2 * w * t * (1 - t), t * t
        d = b0 + b1 + b2
        out.append(((b0 * pa[0] + b1 * k[0] + b2 * pb[0]) / d,
                    (b0 * pa[1] + b1 * k[1] + b2 * pb[1]) / d))
    return out


def resample(poly, ts):
    """Points at normalised arc-length positions ts along a polyline."""
    seg = [0.0]
    for i in range(1, len(poly)):
        seg.append(seg[-1] + math.dist(poly[i - 1], poly[i]))
    total = seg[-1]
    out = []
    for t in ts:
        if total <= 1e-12:
            out.append(poly[0])
            continue
        s = min(max(t, 0.0), 1.0) * total
        i = 1
        while i < len(seg) - 1 and seg[i] < s:
            i += 1
        d = seg[i] - seg[i - 1]
        u = 0.0 if d <= 1e-12 else (s - seg[i - 1]) / d
        out.append(lerp2(poly[i - 1], poly[i], u))
    return out


def offset_poly(pts, d):
    """Offset an open 2D polyline to its left by d."""
    out = []
    n = len(pts)
    for i in range(n):
        a = pts[max(i - 1, 0)]
        b = pts[min(i + 1, n - 1)]
        tx, ty = b[0] - a[0], b[1] - a[1]
        ln = math.hypot(tx, ty) or 1.0
        out.append((pts[i][0] - ty / ln * d, pts[i][1] + tx / ln * d))
    return out


# ==========================================================================
# Aerofoil and lifting-surface geometry
# ==========================================================================

# NACA 64A006 basic thickness form (NACA TN 1368 / Abbott & von Doenhoff),
# half-thickness in percent chord.
_T64A = pchip(list(zip(
    [0, .5, .75, 1.25, 2.5, 5, 7.5, 10, 15, 20, 25, 30, 35, 40, 45, 50, 55, 60,
     65, 70, 75, 80, 85, 90, 95, 100],
    [0, .485, .585, .739, 1.016, 1.399, 1.684, 1.919, 2.283, 2.557, 2.757,
     2.896, 2.977, 2.999, 2.945, 2.825, 2.653, 2.438, 2.188, 1.907, 1.602,
     1.285, .967, .649, .331, .013])))


def half_thickness(f, tc):
    """64A-series half-thickness / chord at chord fraction f."""
    f = min(max(f, 0.0), 1.0)
    return _T64A(100.0 * f) / 100.0 * tc / 0.06


def wing_le(y):
    return X_LE0 + abs(y) * TAN_LE


def wing_chord(y):
    return ROOT_CHORD - abs(y) * (ROOT_CHORD - TIP_CHORD) / HALF_SPAN


def wing_point(y, f, upper, te_min=0.0025):
    """Station-frame point on the wing surface at span y, chord fraction f."""
    c = wing_chord(y)
    x = wing_le(y) + f * c
    t = max(half_thickness(f, WING_TC) * c, te_min * smoothstep(0.5, 1.0, f))
    camber = 0.011 * 4 * f * (1 - f) * c * 0.6  # 64A2xx mean line, approx.
    twist = WING_TWIST_TIP * abs(y) / HALF_SPAN
    z = Z_WING + camber + (t if upper else -t)
    z += (wing_le(y) + 0.4 * c - x) * math.tan(twist)
    return (x, y, z)


def fin_le(z):
    return FIN_XLE0 + (z - FIN_Z0) * FIN_LE_SLOPE


def fin_chord(z):
    return FIN_CR + (FIN_CT - FIN_CR) * (z - FIN_Z0) / (FIN_Z1 - FIN_Z0)


def fin_tc(z):
    return lerp(0.053, 0.03, (z - FIN_Z0) / (FIN_Z1 - FIN_Z0))


# ==========================================================================
# Fuselage feature lines (station frame)
# ==========================================================================

Z_SPINE = pchip([(0.0, -0.47), (0.33, -0.34), (0.85, -0.16), (1.5, 0.04),
                 (2.2, 0.21), (2.75, 0.33), (3.8, 0.41), (4.9, 0.47),
                 (5.5, 0.55), (6.15, 0.66), (7.1, 0.66), (8.5, 0.625),
                 (10.4, 0.59), (11.9, 0.57), (12.9, 0.54), (13.53, 0.50)])
Z_CANTOP = pchip([(2.25, 0.20), (2.5, 0.36), (2.8, 0.52), (3.15, 0.68),
                  (3.6, 0.82), (4.1, 0.895), (4.6, 0.90), (5.2, 0.86),
                  (5.7, 0.79), (6.15, 0.70), (6.5, 0.66)])
Z_BELLY = pchip([(0.0, -0.47), (0.38, -0.57), (1.14, -0.625), (2.27, -0.625),
                 (3.2, -0.575), (3.7, -0.53), (4.6, -0.56), (5.7, -0.62),
                 (10.4, -0.66), (11.8, -0.65), (12.8, -0.57), (13.53, -0.50)])
W_BODY = pchip([(0.0, 0.0), (0.33, 0.15), (0.85, 0.265), (1.5, 0.36),
                (2.27, 0.435), (3.2, 0.50), (4.35, 0.555), (5.7, 0.58),
                (7.1, 0.64), (9.0, 0.70), (10.9, 0.70), (12.1, 0.66),
                (12.9, 0.59), (13.53, 0.53)])
Z_MID = pchip([(0.0, -0.47), (0.95, -0.40), (2.27, -0.245), (3.2, -0.19),
               (7.0, Z_WING), (10.9, -0.13), (12.8, -0.07), (13.53, 0.0)])
# Plan-view outline: LEX edge, wing junction line, aft shelf edge.
Y_EDGE = pchip([(0.0, 0.0), (0.33, 0.155), (0.85, 0.275), (1.5, 0.375),
                (2.27, 0.46), (3.03, 0.545), (3.6, 0.65), (4.54, 0.91),
                (5.3, 1.16), (6.15, 1.37), (X_LEXJ, Y_LEXJ), (8.4, 1.43),
                (X_TE, 1.27), (13.16, 1.265), (13.39, 0.92), (13.53, 0.56)])
# Canopy sill / shoulder line, plan view.
Y_SILL = pchip([(0.0, 0.0), (0.33, 0.105), (0.85, 0.19), (1.5, 0.255),
                (2.27, 0.30), (2.62, 0.31), (3.0, 0.37), (3.5, 0.405),
                (4.3, 0.42), (5.2, 0.40), (5.85, 0.34), (6.4, 0.31),
                (7.5, 0.33), (9.0, 0.36), (11.0, 0.37), (13.53, 0.375)])
# Sill height as a fraction of the way from Z_MID to Z_SPINE.
R_SILL = pchip([(0.0, 0.707), (2.0, 0.72), (2.7, 0.90), (5.6, 0.88),
                (6.4, 0.72), (13.53, 0.707)])
# Intake trunk: half-width, bottom, height of the widest line.
TR_W = pchip([(3.7, 0.725), (4.45, 0.725), (5.5, 0.72), (7.5, 0.71), (10.0, 0.69)])
TR_BOT = pchip([(3.7, -1.20), (4.45, -1.15), (6.0, -1.05), (10.4, -0.99)])
TR_ZMW = pchip([(3.7, -0.76), (4.45, -0.72), (5.5, -0.60), (10.4, -0.55)])
# Fin base fairing / dorsal fillet: height above the spine, half-width.
H_RIDGE = pchip([(9.2, 0.0), (9.8, 0.06), (10.4, 0.22), (10.85, 0.42),
                 (11.15, 0.53), (14.2, 0.53)])
RIDGE_HW = 0.13

# Ring layout (right half): T, 3 on the top arc, S, 3 on the upper side, U,
# L, 3 on the lower side, C, 4 on the belly arc, B.
N_TS, N_SU, N_LC, N_CB = 3, 3, 3, 4
I_T = 0
I_S = I_T + N_TS + 1
I_U = I_S + N_SU + 1
I_L = I_U + 1
I_C = I_L + N_LC + 1
I_B = I_C + N_CB + 1
NH = I_B + 1
NR = 2 * NH


def canopy_ness(x):
    return smoothstep(2.3, 2.75, x) * (1.0 - smoothstep(5.9, 6.5, x))


def lex_ness(x):
    return smoothstep(1.6, 3.3, x)


def trunk_ness(x):
    if x < X_DIV - 1e-6:
        return 0.0
    return 1.0 - smoothstep(10.6, 12.4, x)


def ridge_dx(x):
    """Aft shear of the fin base fairing so it overhangs the nozzle."""
    return 0.50 * smoothstep(12.2, X_FUS_END, x)


def z_top(x):
    zs = Z_SPINE(x)
    if 2.25 < x < 6.5:
        return max(zs, Z_CANTOP(x))
    return zs


def edge_half_t(x):
    """Half-thickness of the LEX edge / aft shelf edge."""
    nose = 0.035 * min(1.0, W_BODY(x) / 0.4 + 0.05)
    lex = lerp(nose, 0.012, smoothstep(2.0, 3.4, x))
    return lerp(lex, 0.06, smoothstep(X_TE, X_TE + 0.5, x))


def junction_fraction(x):
    """Wing chord fraction of the junction line at station x."""
    y = Y_EDGE(x)
    return (x - wing_le(y)) / wing_chord(y)


def edge_points(x):
    """U and L: upper and lower vertex of the LEX edge / wing root / shelf."""
    y = max(Y_EDGE(x), W_BODY(x) + 0.002)
    if X_LEXJ <= x <= X_TE + 1e-6:
        f = min(max(junction_fraction(x), 0.006), 1.0)
        pu, pl = wing_point(y, f, True), wing_point(y, f, False)
        return (pu[1], pu[2]), (pl[1], pl[2])
    te = edge_half_t(x)
    zm = Z_MID(x)
    if x > X_TE:
        # ease from the wing trailing edge height into the shelf
        zw = wing_point(1.27, 1.0, True)[2]
        zm = lerp(zw, zm, smoothstep(X_TE, X_TE + 0.6, x))
    return (y, zm + te), (y, zm - te)


def _body_corner(x):
    """C on the plain body: a point low on the body's lower ellipse."""
    w, zm, zb = W_BODY(x), Z_MID(x), Z_BELLY(x)
    phi = math.radians(lerp(40.0, 25.0, smoothstep(2.0, 3.6, x)))
    return (w * math.cos(phi), zm - (zm - zb) * math.sin(phi)), phi


def _belly_arc(x, n=24):
    """Plain-body belly from C to the bottom centre."""
    w, zm, zb = W_BODY(x), Z_MID(x), Z_BELLY(x)
    _, phi = _body_corner(x)
    return [(w * math.cos(lerp(phi, math.pi / 2, i / n)),
             zm - (zm - zb) * math.sin(lerp(phi, math.pi / 2, i / n)))
            for i in range(n + 1)]


def _trunk_outline(x, c):
    """Intake trunk outer contour from corner c round to the bottom centre."""
    xx = min(max(x, X_LIP), 10.4)
    wt, zb, zmw = TR_W(xx), TR_BOT(xx), TR_ZMW(xx)
    m = (wt, zmw)
    pts = []
    if math.dist(c, m) > 1e-4:
        pts += conic(c, m, (wt, lerp(c[1], zmw, 0.25)), 0.75, 12)[:-1]
    e = 2.5
    n = 28
    for i in range(n + 1):
        a = (math.pi / 2) * i / n
        cy, sy = math.cos(a), math.sin(a)
        pts.append((wt * cy ** (2 / e), zmw - (zmw - zb) * sy ** (2 / e)))
    return pts


def cowl_top_z(x):
    return Z_BELLY(min(x, X_DIV)) - DIV_GAP


def cowl_section(x):
    """Free-standing intake cowl ahead of the diverter end: (top, lower),
    each a dense polyline from the shoulder K=(TR_W, TR_ZMW); top runs over
    the splitter plate to the centre, lower round the cowl to the keel."""
    xx = min(max(x, X_LIP), X_DIV)
    wt, zmw, zt = TR_W(xx), TR_ZMW(xx), cowl_top_z(xx)
    e, n = 4.5, 32
    top = []
    for i in range(n + 1):
        a = (math.pi / 2) * i / n
        top.append((wt * math.cos(a) ** (2 / e),
                    zmw + (zt - zmw) * math.sin(a) ** (2 / e)))
    return top, _trunk_outline(xx, (wt, zmw))


COWL_TOP_T = [0.0, 0.12, 0.24, 0.42, 0.70, 0.96]

CB_T = [0.20, 0.42, 0.63, 0.83]
LC_T = [0.0, 0.3, 0.6, 0.82, 1.0]


def lower_half(x, force_trunk=False):
    """[L, 3 on LC, C, 4 on CB, B] at station x as (y, z)."""
    _, (yl, zl) = edge_points(x)
    w, zm, zb = W_BODY(x), Z_MID(x), Z_BELLY(x)
    cb, phi = _body_corner(x)
    m = lex_ness(x)
    # plain body: under the LEX inwards, fillet, down the lower ellipse
    a0 = 0.26 * m
    side = (w * math.cos(a0), zm - (zm - zb) * math.sin(a0))
    path_b = [(yl, zl)]
    if math.dist((yl, zl), side) > 1e-4:
        k = (side[0] + 0.12 * (yl - side[0]), zl)
        path_b = conic((yl, zl), side, k, 0.8, 12)[:-1]
    path_b += [(w * math.cos(lerp(a0, phi, i / 10)),
                zm - (zm - zb) * math.sin(lerp(a0, phi, i / 10)))
               for i in range(11)]
    lc_b = resample(path_b, LC_T)
    belly_b = resample(_belly_arc(x), [0.0] + CB_T + [1.0])
    tn = trunk_ness(x)
    if tn <= 0.0 and not force_trunk:
        lc, cbp = lc_b, belly_b
    else:
        xx = min(max(x, X_LIP), 10.4)
        ct = (TR_W(xx), TR_ZMW(xx))
        mc = 1.0
        c = ct
        k = (c[0] + 0.10 * (yl - c[0]), zl - 0.02)
        lc_t = resample(conic((yl, zl), c, k, 0.85, 16), LC_T)
        tr = resample(_trunk_outline(x, c), [0.0] + CB_T + [1.0])
        g = 1.0 if force_trunk else tn
        lc = [lerp2(p, q, mc * g) for p, q in zip(lc_b, lc_t)]
        cbp = [lerp2(p, q, g) for p, q in zip(belly_b, tr)]
        lc[-1] = cbp[0]
    yb = min(0.04, 0.3 * w + 0.002)
    cbp[-1] = (yb, cbp[-1][1])
    return lc[:-1] + cbp


def upper_half(x):
    """[T, 3 on TS, S, 3 on SU, U] at station x as (y, z), no fin fairing."""
    (yu, zu), _ = edge_points(x)
    zm, zsp, zt = Z_MID(x), Z_SPINE(x), z_top(x)
    ys = Y_SILL(x)
    zs = zm + R_SILL(x) * (zsp - zm)
    cn = canopy_ness(x)
    # top arc: an ellipse through S whose centre rises to the sill under the
    # canopy (glass near vertical at the rail)
    hump = smoothstep(5.9, 7.2, x) * (1 - smoothstep(12.0, 13.5, x))
    cz = max(cn * (1.0 - hump), 0.55 * hump)
    zc = zm + cz * (zs - zm)
    b = max(zt - zc, 1e-4)
    ths = math.acos(min(max((zs - zc) / b, -0.999), 0.999))
    a = ys / max(math.sin(ths), 1e-3)
    tt = [lerp(p, q, cn) for p, q in zip([0.32, 0.62, 0.84], [0.36, 0.70, 0.965])]
    ts_pts = [(a * math.sin(ths * t), zc + b * math.cos(ths * t))
              for t in [0.0] + tt + [1.0]]
    ts_pts[0] = (min(0.035, 0.25 * ys + 0.001), zt)
    # upper side: convex on the nose, a broad concave blend over the LEX,
    # the wing root and the aft shelf
    m = lex_ness(x)
    s = ts_pts[-1]
    k_cvx = (yu, s[1])
    k_ccv = (s[0] + 0.34 * (yu - s[0]), zu + 0.10 * (s[1] - zu))
    su = resample(conic(s, (yu, zu), lerp2(k_cvx, k_ccv, m),
                        lerp(0.707, 0.62, m), 24), [0.0, 0.27, 0.54, 0.8, 1.0])
    return ts_pts + su[1:]


def ring_half(x):
    """Right half ring at station x: NH points (x, y, z)."""
    pts = [(x, p[0], p[1]) for p in upper_half(x) + lower_half(x)]
    # windscreen: the top of the ring leans forward, so the canopy's front
    # edge is a bow and not a straight cut
    g = math.exp(-((x - 2.62) / 0.42) ** 2)
    if g > 1e-3:
        for i, wgt in zip(range(I_T, I_S), (1.0, 0.9, 0.62, 0.22)):
            xi = x - 0.34 * g * wgt
            p = upper_half(xi)[i]
            pts[i] = (xi, p[0], p[1])
    # fin base fairing / dorsal fillet on the top arc
    dx = ridge_dx(x)
    hr = H_RIDGE(x + dx) if x > 9.2 else 0.0
    if hr > 1e-4:
        zsp = Z_SPINE(x)
        hw = max(RIDGE_HW * smoothstep(0.0, 0.30, hr), 0.03)
        ridge = [(x + dx, pts[I_T][1], zsp + hr),
                 (x + dx, hw, zsp + hr - min(0.05, 0.3 * hr)),
                 (x + 0.8 * dx, hw * 1.12, zsp + min(0.10, 0.25 * hr)),
                 (x + 0.25 * dx, lerp(pts[3][1], hw * 2.2, 0.5), pts[3][2])]
        g = smoothstep(0.0, 0.10, hr)
        for i in range(4):
            pts[i] = tuple(lerp(p, q, g) for p, q in zip(pts[i], ridge[i]))
    return pts


# ==========================================================================
# Station list
# ==========================================================================

WING_F = [0.006, 0.05, 0.115, 0.22, 0.36, 0.50, 0.63, 0.74, 0.825, 0.915, 1.0]
WC_LEF, WC_FLAP = 2, 8  # hinge columns in WING_F
WING_F_LEF_TIP, WING_F_FLAP_TIP = 0.19, 0.733
WING_RIBS = [1.80, 2.15, 2.55, 2.90, 3.25, 3.70, 4.15, HALF_SPAN]
J_FLAP_END = 5  # flaperon ends at WING_RIBS[J_FLAP_END - 1]
FIN_F = [0.008, 0.10, 0.25, 0.42, 0.58, 0.72, 0.86, 1.0]
FC_HINGE = 5
FIN_F_HINGE_TIP = 0.70
FIN_ROWS = [1.24, 1.70, 2.15, 2.55, 2.90, FIN_Z1]
R_RUD0, R_RUD1 = 1, 5  # rudder between these rows


def build_stations():
    base = [0.04, 0.13, 0.28, 0.50, 0.78, 1.10, X_RADOME, 1.80, 2.20, X_CAN0,
            2.95, 3.25, 3.52, X_LIP, 4.05, 4.45, 4.85, X_BOW[0], X_BOW[1],
            X_CAN1, 6.30, 6.75]
    wing_x = [X_TE if f >= 1.0 else
              bisect(lambda x, f=f: junction_fraction(x) - f, X_LEXJ - 0.05, X_TE)
              for f in WING_F]
    c0, le0 = fin_chord(FIN_BASE_Z), fin_le(FIN_BASE_Z)
    fin_x = [bisect(lambda x, f=f: x + ridge_dx(x) - (le0 + f * c0),
                    10.5, X_FUS_END) for f in FIN_F]
    need = wing_x + fin_x
    xs = list(need)
    for x in base + [11.02, X_FUS_END]:
        if all(abs(x - q) >= 0.09 for q in need):
            xs.append(x)
    xs.sort()

    def idx(v):
        return min(range(len(xs)), key=lambda i: abs(xs[i] - v))

    return xs, [idx(x) for x in wing_x], [idx(x) for x in fin_x]


# ==========================================================================
# Cage assembly: parts hold faces over shared, keyed vertices
# ==========================================================================


class Cage:
    def __init__(self):
        self.pos = {}  # key -> station-frame point
        self.parts = {}  # part -> list of (keys, material)
        self.creases = {}  # part -> list of (key, key, value)
        self.corners = set()  # keys of vertices kept sharp in every part

    def face(self, part, keys, mat="paint_light"):
        self.parts.setdefault(part, []).append((tuple(keys), mat))

    def crease(self, part, a, b, v=1.0):
        self.creases.setdefault(part, []).append((a, b, v))

    def mid(self, a, b):
        return [0.5 * (u + v) for u, v in zip(self.pos[a], self.pos[b])]


def rk(i, k):
    return ("r", i, k % NR)


def rkey(i, half_index, side):
    """Ring vertex by half index; side +1 right, -1 left."""
    return ("r", i, half_index if side > 0 else NR - 1 - half_index)


def _lip_rake(z):
    """Intake face rake: the splitter plate leads the lower lip (side photo:
    a straight raked face, about 0.45 m over the cowl height)."""
    zt, zb = cowl_top_z(X_LIP), TR_BOT(X_LIP)
    return 0.45 * min(max((zt - z) / (zt - zb), 0.0), 1.0)


def build_airframe_cage():
    cg = Cage()
    xs, wing_st, fin_st = build_stations()
    n = len(xs)

    def near(v):
        return min(range(n), key=lambda i: abs(xs[i] - v))

    i_lip, i_c0, i_c1 = near(X_DIV), near(X_CAN0), near(X_CAN1)
    i_b0, i_rad = near(X_BOW[0]), near(X_RADOME)
    i_w0, i_w1 = wing_st[0], wing_st[-1]
    i_lefh, i_flph = wing_st[WC_LEF], wing_st[WC_FLAP]
    i_f0, i_f1 = fin_st[0], fin_st[-1]

    # ---- ring vertices ---------------------------------------------------
    for i, x in enumerate(xs):
        h = ring_half(x)
        for k, p in enumerate(h):
            cg.pos[("r", i, k)] = p
            cg.pos[("r", i, NR - 1 - k)] = (p[0], -p[1], p[2])

    # ---- ring strips -----------------------------------------------------
    for i in range(n - 1):
        for k in range(NR):
            k2 = (k + 1) % NR
            hk = k if k < NH else NR - 1 - k
            hk2 = k2 if k2 < NH else NR - 1 - k2
            lo_h, hi_h = min(hk, hk2), max(hk, hk2)
            is_top = k == NR - 1
            is_bottom = k == NH - 1
            if i == i_lip - 1 and (lo_h >= I_C or is_bottom):
                # the forebody belly ends on the diverter wedge line
                def wk(kk):
                    hh = kk if kk < NH else NR - 1 - kk
                    if hh == I_C:
                        return rk(i + 1, kk)
                    return ("w", hh - I_C, 1 if kk < NH else -1)
                cg.face("airframe", [rk(i, k), rk(i, k2), wk(k2), wk(k)])
                continue
            if (lo_h, hi_h) == (I_U, I_L) and i_lefh <= i < i_flph:
                continue  # the wing box grows out of the body here
            if is_top and i_f0 <= i < i_f1:
                continue  # the fin grows out of its base fairing here
            part, mat = "airframe", "paint_light"
            if i < i_rad:
                mat = "radome"
            if i_c0 <= i < i_c1 and (hi_h <= I_S or is_top):
                part, mat = "canopy", "canopy"
                if hi_h == I_S or i == i_b0 or i == i_c0:
                    mat = "canopy_frame"
            cg.face(part, [rk(i, k), rk(i, k2), rk(i + 1, k2), rk(i + 1, k)], mat)
    cg.pos[("nose",)] = (0.0, 0.0, Z_MID(0.0))
    for k in range(NR):
        cg.face("airframe", [("nose",), rk(0, k + 1), rk(0, k)], "radome")
    for k in range(NR):  # aft rim; the nozzle closes it
        p = cg.pos[rk(n - 1, k)]
        cg.pos[("rim", k)] = (p[0] + 0.02, p[1] * 0.88, p[2] * 0.88)
        cg.face("airframe", [rk(n - 1, k), rk(n - 1, k + 1),
                             ("rim", (k + 1) % NR), ("rim", k)], "nozzle_inner")
    cg.face("airframe", [("rim", k) for k in range(NR)], "nozzle_inner")

    # sharp LEX and shelf edge, crisp canopy rail
    for i in range(n - 1):
        v = 0.75 * smoothstep(1.8, 3.2, xs[i]) * (1 - smoothstep(12.8, 13.4, xs[i]))
        if v > 0.01 and not (i_w0 <= i < i_w1):
            for s in (1, -1):
                for h in (I_U, I_L):
                    cg.crease("airframe", rkey(i, h, s), rkey(i + 1, h, s), v)
        if i_c0 <= i < i_c1:
            for s in (1, -1):
                for part in ("airframe", "canopy"):
                    cg.crease(part, rkey(i, I_S, s), rkey(i + 1, I_S, s), 0.5)

    _build_intake(cg, xs, i_lip)
    _build_wing(cg, xs, wing_st)
    _build_fin(cg, fin_st)
    return cg, xs


def _build_intake(cg, xs, i_div):
    """Free-standing cowl from the lip to the diverter end, splitter plate,
    diverter slot closing in a wedge, lip and duct down to the fan face."""
    nseg = N_CB + 1
    ts = [0.0] + CB_T + [1.0]
    t_lip = 0.045

    def loop_pts(x, d=0.0):
        """22-point closed cowl section, optionally inset by d (duct)."""
        top, low = cowl_section(x)
        if d > 0.0:
            # scale about the section centre: a uniform wall without the
            # self-intersections a true offset makes in the tight shoulder
            xx = min(max(x, X_LIP), X_DIV)
            wt, zt, zb = TR_W(xx), cowl_top_z(xx), TR_BOT(xx)
            zc, hh = 0.5 * (zt + zb), 0.5 * (zt - zb)
            sy, sz = (wt - d) / wt, (hh - d) / hh
            top = [(q[0] * sy, zc + (q[1] - zc) * sz) for q in top]
            low = [(q[0] * sy, zc + (q[1] - zc) * sz) for q in low]
        tp = resample(top, COWL_TOP_T)
        lp = resample(low, ts)
        return tp[0], tp[1:], lp[1:]

    def put(tag, x_of, sec, sx=1.0, dz=0.0):
        k0, tp, lp = sec
        for side in (1, -1):
            cg.pos[(tag, "k", side)] = (x_of(k0[1]), k0[0] * sx * side, k0[1] + dz)
            for j, q in enumerate(tp, start=1):
                y = q[0] if j < len(tp) else max(q[0], 0.035)
                cg.pos[(tag, "t", j, side)] = (x_of(q[1]), y * sx * side, q[1] + dz)
            for j, q in enumerate(lp, start=1):
                y = q[0] if j < len(lp) else max(q[0], 0.035)
                cg.pos[(tag, "o", j, side)] = (x_of(q[1]), y * sx * side, q[1] + dz)

    def loop(tag):
        nt = len(COWL_TOP_T) - 1
        return ([(tag, "k", 1)] + [(tag, "t", j, 1) for j in range(1, nt + 1)]
                + [(tag, "t", j, -1) for j in range(nt, 0, -1)] + [(tag, "k", -1)]
                + [(tag, "o", j, -1) for j in range(1, nseg + 1)]
                + [(tag, "o", j, 1) for j in range(nseg, 0, -1)])

    def strip(part, la, lb, mat="paint_light"):
        for a in range(len(la)):
            b = (a + 1) % len(la)
            cg.face(part, [la[a], la[b], lb[b], lb[a]], mat)

    x_div = xs[i_div]
    xm = 0.5 * (X_LIP + x_div)
    put("ln", lambda z: X_LIP + _lip_rake(z), loop_pts(X_LIP, t_lip * 0.5))
    put("c0", lambda z: X_LIP + 0.05 + _lip_rake(z), loop_pts(X_LIP))
    put("c1", lambda z: xm + 0.45 * _lip_rake(z), loop_pts(xm))
    put("d0", lambda z: X_LIP + 0.06 + _lip_rake(z), loop_pts(X_LIP, t_lip))
    # diverter wedge line: plate top and forebody belly meet at x_div
    _, tp, _ = loop_pts(x_div)
    belly = resample(_belly_arc(x_div), ts)
    nt = len(tp)
    assert nt == nseg, "top chain must match the belly chain C..B"
    for side in (1, -1):
        for j in range(1, nt + 1):
            q = tp[j - 1]
            zb = belly[j][1]
            y = max(q[0], 0.035) if j == nt else q[0]
            cg.pos[("w", j, side)] = (x_div, y * side, 0.5 * (q[1] + zb))
    c_r, c_l = rkey(i_div, I_C, 1), rkey(i_div, I_C, -1)
    join = ([c_r] + [("w", j, 1) for j in range(1, nt + 1)]
            + [("w", j, -1) for j in range(nt, 0, -1)] + [c_l]
            + [rkey(i_div, I_C + j, -1) for j in range(1, nseg + 1)]
            + [rkey(i_div, I_C + j, 1) for j in range(nseg, 0, -1)])
    strip("airframe", loop("c0"), loop("c1"))
    strip("airframe", loop("c1"), join)
    strip("airframe", loop("ln"), loop("c0"))
    strip("airframe", loop("d0"), loop("ln"), "intake_inner")
    # duct: stays inside the plate up to the slot end, then rises to the fan
    stages = [(0.42, 1.0, 0.0), (x_div - X_LIP + 0.1, 1.0, 0.0),
              (1.6, 0.93, 0.10), (2.6, 0.84, 0.22)]
    prev = "d0"
    for m, (d, sx, dz) in enumerate(stages, start=1):
        f = max(0.0, 1.0 - d / 0.9)
        put(f"d{m}", lambda z, d=d, f=f: X_LIP + d + f * _lip_rake(z),
            loop_pts(X_LIP + d, t_lip), sx, dz)
        strip("airframe", loop(f"d{m}"), loop(prev), "intake_inner")
        prev = f"d{m}"
    cg.face("airframe", loop(prev), "fan_face")
    # crisp splitter plate edge and slot end
    for tag in ("ln",):
        lp = loop(tag)
        for a in range(len(lp)):
            cg.crease("airframe", lp[a], lp[(a + 1) % len(lp)], 0.35)
    for a in range(len(join) // 2):
        cg.crease("airframe", join[a], join[a + 1], 0.45)


def _build_wing(cg, xs, wing_st):
    cols = []
    for i in wing_st:
        yj = Y_EDGE(xs[i])
        cols.append((i, yj, min(max(junction_fraction(xs[i]), 0.006), 1.0)))
    ft_map = pchip([(0.0, 0.0), (cols[0][2], 0.008),
                    (cols[WC_LEF][2], WING_F_LEF_TIP),
                    (cols[WC_FLAP][2], WING_F_FLAP_TIP), (1.0, 1.0)])
    nc, nrib = len(cols), len(WING_RIBS)

    for side in (1, -1):
        sfx = "r" if side > 0 else "l"
        lef, flp = f"lef_{sfx}", f"flaperon_{sfx}"

        def key(j, c, up, side=side):
            if j == 0:
                return rkey(cols[c][0], I_U if up else I_L, side)
            return ("w", side, j, c, up)

        for j in range(1, nrib + 1):
            y = WING_RIBS[j - 1]
            for c, (i, yj, fr) in enumerate(cols):
                ft = 1.0 if fr >= 1.0 else ft_map(fr)
                f = lerp(fr, ft, (y - yj) / (HALF_SPAN - yj))
                for up in (True, False):
                    p = wing_point(y, f, up)
                    cg.pos[("w", side, j, c, up)] = (p[0], p[1] * side, p[2])

        def part_of(j, c, lef=lef, flp=flp):
            if c < WC_LEF:
                return lef
            if c >= WC_FLAP and j < J_FLAP_END:
                return flp
            return "airframe"

        def span_strip(part, c, j0, j1, mat, crease, key=key):
            for j in range(j0, j1):
                cg.face(part, [key(j, c, True), key(j, c, False),
                               key(j + 1, c, False), key(j + 1, c, True)], mat)
                if crease:
                    for up in (True, False):
                        cg.crease(part, key(j, c, up), key(j + 1, c, up))

        def chord_strip(part, j, c0, c1, key=key):
            for c in range(c0, c1):
                cg.face(part, [key(j, c, True), key(j, c + 1, True),
                               key(j, c + 1, False), key(j, c, False)],
                        "paint_dark")
                for up in (True, False):
                    cg.crease(part, key(j, c, up), key(j, c + 1, up))

        for j in range(nrib):
            for c in range(nc - 1):
                for up in (True, False):
                    cg.face(part_of(j, c), [key(j, c, up), key(j, c + 1, up),
                                            key(j + 1, c + 1, up), key(j + 1, c, up)])
            span_strip(part_of(j, 0), 0, j, j + 1, "paint_light", False)
            span_strip(part_of(j, nc - 2), nc - 1, j, j + 1, "paint_light", True)
        # hinge walls on both sides of each cut
        for part in (lef, "airframe"):
            span_strip(part, WC_LEF, 0, nrib, "paint_dark", True)
        for part in (flp, "airframe"):
            span_strip(part, WC_FLAP, 0, J_FLAP_END, "paint_dark", True)
            chord_strip(part, J_FLAP_END, WC_FLAP, nc - 1)
        # tip, and the movable surfaces' inboard ends against the body
        chord_strip(lef, nrib, 0, WC_LEF)
        chord_strip("airframe", nrib, WC_LEF, nc - 1)
        chord_strip(lef, 0, 0, WC_LEF)
        chord_strip(flp, 0, WC_FLAP, nc - 1)
        for up in (True, False):
            for j, c in ((0, WC_FLAP), (J_FLAP_END, WC_FLAP), (J_FLAP_END, nc - 1),
                         (0, nc - 1), (0, WC_LEF), (nrib, WC_LEF), (nrib, 0),
                         (0, 0), (nrib, nc - 1)):
                cg.corners.add(key(j, c, up))
        a = cg.mid(key(0, WC_FLAP, True), key(0, WC_FLAP, False))
        b = cg.mid(key(J_FLAP_END, WC_FLAP, True), key(J_FLAP_END, WC_FLAP, False))
        RIG[flp] = {"kind": "flaperon", "pivot": a if side > 0 else b,
                    "to": b if side > 0 else a, "limits_deg": [-21.5, 20.0]}
        a = cg.mid(key(0, WC_LEF, True), key(0, WC_LEF, False))
        b = cg.mid(key(nrib, WC_LEF, True), key(nrib, WC_LEF, False))
        RIG[lef] = {"kind": "lef", "pivot": b if side > 0 else a,
                    "to": a if side > 0 else b, "limits_deg": [-2.0, 25.0]}


def _build_fin(cg, fin_st):
    nc, nrow = len(fin_st), len(FIN_ROWS)
    c0, le0 = fin_chord(FIN_BASE_Z), fin_le(FIN_BASE_Z)
    fr = [min(max((cg.pos[("r", i, 0)][0] - le0) / c0, 0.008), 1.0)
          for i in fin_st]
    ft_map = pchip([(0.0, 0.0), (fr[FC_HINGE], FIN_F_HINGE_TIP), (1.0, 1.0)])

    def thick(f, z):
        return max(half_thickness(f, fin_tc(z)) * fin_chord(z),
                   0.003 * smoothstep(0.5, 1.0, f))

    def key(side, r, c):
        if r == 0:
            return rkey(fin_st[c], I_T, side)
        return ("f", side, r, c)

    for r in range(1, nrow + 1):
        z = FIN_ROWS[r - 1]
        s = (z - FIN_BASE_Z) / (FIN_Z1 - FIN_BASE_Z)
        for c in range(nc):
            f = lerp(fr[c], ft_map(fr[c]), s)
            for side in (1, -1):
                cg.pos[("f", side, r, c)] = (fin_le(z) + f * fin_chord(z),
                                             thick(f, z) * side, z)
    for c, i in enumerate(fin_st):  # ring top vertices take the root section
        for side in (1, -1):
            k = rkey(i, I_T, side)
            p = cg.pos[k]
            cg.pos[k] = (p[0], thick(fr[c], FIN_BASE_Z) * side, p[2])

    def part_of(r, c):
        return "rudder" if (c >= FC_HINGE and R_RUD0 <= r < R_RUD1) else "airframe"

    for r in range(nrow):
        for c in range(nc - 1):
            for side in (1, -1):
                cg.face(part_of(r, c), [key(side, r, c), key(side, r, c + 1),
                                        key(side, r + 1, c + 1), key(side, r + 1, c)])
        for c in (0, nc - 1):
            part = part_of(r, min(c, nc - 2))
            cg.face(part, [key(1, r, c), key(-1, r, c), key(-1, r + 1, c),
                           key(1, r + 1, c)])
            if c:
                for side in (1, -1):
                    cg.crease(part, key(side, r, c), key(side, r + 1, c))
    for c in range(nc - 1):  # tip cap
        cg.face("airframe", [key(1, nrow, c), key(1, nrow, c + 1),
                             key(-1, nrow, c + 1), key(-1, nrow, c)])
        for side in (1, -1):
            cg.crease("airframe", key(side, nrow, c), key(side, nrow, c + 1), 0.8)
    for part in ("airframe", "rudder"):  # rudder cut walls
        for r in range(R_RUD0, R_RUD1):
            cg.face(part, [key(1, r, FC_HINGE), key(-1, r, FC_HINGE),
                           key(-1, r + 1, FC_HINGE), key(1, r + 1, FC_HINGE)],
                    "paint_dark")
            for side in (1, -1):
                cg.crease(part, key(side, r, FC_HINGE), key(side, r + 1, FC_HINGE))
        for r in (R_RUD0, R_RUD1):
            for c in range(FC_HINGE, nc - 1):
                cg.face(part, [key(1, r, c), key(1, r, c + 1), key(-1, r, c + 1),
                               key(-1, r, c)], "paint_dark")
                for side in (1, -1):
                    cg.crease(part, key(side, r, c), key(side, r, c + 1))
    for side in (1, -1):
        for r, c in ((R_RUD0, FC_HINGE), (R_RUD1, FC_HINGE), (R_RUD0, nc - 1),
                     (R_RUD1, nc - 1), (nrow, nc - 1), (nrow, 0)):
            cg.corners.add(key(side, r, c))
    RIG["rudder"] = {"kind": "rudder",
                     "pivot": cg.mid(key(1, R_RUD0, FC_HINGE), key(-1, R_RUD0, FC_HINGE)),
                     "to": cg.mid(key(1, R_RUD1, FC_HINGE), key(-1, R_RUD1, FC_HINGE)),
                     "limits_deg": [-30.0, 30.0]}


# ==========================================================================
# Blender objects
# ==========================================================================

MATS = {}
RIG = {}
SUBDIV = 2


def material(name, color, rough=0.5, metal=0.0, transmission=0.0, ior=1.45,
             emission=None):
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
    if emission is not None:
        bsdf.inputs["Emission Color"].default_value = (*emission, 1.0)
        bsdf.inputs["Emission Strength"].default_value = 1.0
    m.diffuse_color = (*color, 1.0)
    MATS[name] = m
    return m


def make_materials():
    material("paint_light", (0.17, 0.185, 0.20), rough=0.5)
    material("paint_dark", (0.075, 0.085, 0.095), rough=0.5)
    material("radome", (0.14, 0.15, 0.16), rough=0.45)
    material("canopy", (0.93, 0.80, 0.55), rough=0.02, transmission=1.0, ior=1.5)
    material("canopy_frame", (0.09, 0.10, 0.11), rough=0.45)
    material("cockpit", (0.03, 0.032, 0.035), rough=0.7)
    material("seat", (0.05, 0.055, 0.05), rough=0.8)
    material("helmet", (0.35, 0.36, 0.34), rough=0.4)
    material("intake_inner", (0.55, 0.55, 0.53), rough=0.55)
    material("fan_face", (0.015, 0.015, 0.015), rough=0.6, metal=0.8)
    material("nozzle", (0.30, 0.28, 0.26), rough=0.42, metal=1.0)
    material("nozzle_inner", (0.05, 0.045, 0.04), rough=0.6, metal=0.6)
    material("gear_white", (0.72, 0.72, 0.70), rough=0.4)
    material("chrome", (0.80, 0.80, 0.80), rough=0.15, metal=1.0)
    material("tyre", (0.015, 0.015, 0.015), rough=0.85)
    material("missile", (0.62, 0.63, 0.62), rough=0.45)
    material("pitot", (0.55, 0.55, 0.55), rough=0.3, metal=1.0)
    material("light_red", (0.8, 0.02, 0.02), rough=0.2, emission=(0.6, 0, 0))
    material("light_green", (0.02, 0.8, 0.05), rough=0.2, emission=(0, 0.5, 0))


def new_object(name, parent=None):
    me = bpy.data.meshes.new(name)
    ob = bpy.data.objects.new(name, me)
    bpy.context.scene.collection.objects.link(ob)
    if parent is not None:
        ob.parent = parent
    return ob


def cage_to_objects(cg, root):
    objs = {}
    for part, faces in cg.parts.items():
        keys, index = [], {}
        for fk, _ in faces:
            for k in fk:
                if k not in index:
                    index[k] = len(keys)
                    keys.append(k)
        ob = new_object(part, root)
        me = ob.data
        bm = bmesh.new()
        vl = bm.verts.layers.float.new("crease_vert")
        cl = bm.edges.layers.float.new("crease_edge")
        bv = [bm.verts.new(to_model(cg.pos[k])) for k in keys]
        mats = []
        for fk, mat in faces:
            if mat not in mats:
                mats.append(mat)
            try:
                f = bm.faces.new([bv[index[k]] for k in fk])
            except ValueError:
                continue
            f.material_index = mats.index(mat)
            f.smooth = True
        for k in cg.corners:
            if k in index:
                bv[index[k]][vl] = 1.0
        for a, b, v in cg.creases.get(part, []):
            if a in index and b in index:
                e = bm.edges.get((bv[index[a]], bv[index[b]]))
                if e is not None:
                    e[cl] = max(e[cl], v)
        bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
        bm.to_mesh(me)
        bm.free()
        for m in mats:
            me.materials.append(MATS[m])
        mod = ob.modifiers.new("subdiv", "SUBSURF")
        mod.levels = mod.render_levels = SUBDIV
        mod.boundary_smooth = "PRESERVE_CORNERS"
        objs[part] = ob
    return objs


def build_mesh(ob, verts, faces, face_mats, mat_names, smooth_angle=None):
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
    verts, faces, fm = [], [], []
    n = len(rings[0])
    for r in rings:
        verts.extend(r)
    seg = n if closed_ring else n - 1
    for i in range(len(rings) - 1):
        a0, b0 = i * n, (i + 1) * n
        for j in range(seg):
            j1 = (j + 1) % n
            faces.append([a0 + j, a0 + j1, b0 + j1, b0 + j])
            fm.append(ring_mats(i, j) if ring_mats else 0)
    for flag, ring_i, cm, flip in ((close_start, 0, cap_mats[0], True),
                                   (close_end, len(rings) - 1, cap_mats[1], False)):
        if not flag:
            continue
        c = sum((Vector(p) for p in rings[ring_i]), Vector()) / n
        ci = len(verts)
        verts.append(tuple(c))
        base = ring_i * n
        for j in range(seg):
            a, b = base + j, base + (j + 1) % n
            faces.append([ci, b, a] if flip else [ci, a, b])
            fm.append(cm)
    return verts, faces, fm


def lathe(profile, origin, axis, n=32, close_start=True, close_end=True,
          mat=0):
    origin, axis = Vector(origin), Vector(axis).normalized()
    u = axis.orthogonal().normalized()
    v = axis.cross(u).normalized()
    rings = [[tuple(origin + axis * t + (u * math.cos(2 * math.pi * k / n)
                                         + v * math.sin(2 * math.pi * k / n)) * r)
              for k in range(n)] for t, r in profile]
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


def surface(le0, te0, le1, te1, normal, tc0, tc1=None, nf=16, ns=8):
    """Closed thin aerofoil surface between a root and a tip chord."""
    le0, te0, le1, te1 = map(Vector, (le0, te0, le1, te1))
    nrm = Vector(normal).normalized()
    tc1 = tc0 if tc1 is None else tc1
    rings = []
    for si in range(ns + 1):
        s = si / ns
        le, te = le0.lerp(le1, s), te0.lerp(te1, s)
        chord = (te - le).length
        tc = lerp(tc0, tc1, s)
        fs = [0.5 - 0.5 * math.cos(math.pi * k / nf) for k in range(nf + 1)]
        ring = [tuple(le + (te - le) * f + nrm * half_thickness(f, tc) * chord)
                for f in reversed(fs)]
        ring += [tuple(le + (te - le) * f - nrm * half_thickness(f, tc) * chord)
                 for f in fs]
        rings.append(ring)
    return loft(rings, close_start=True, close_end=True)


def mirror_y(part):
    v, f, m = part
    return ([(p[0], -p[1], p[2]) for p in v], [list(reversed(x)) for x in f], m)


def to_gltf(p):
    m = to_model(p)
    return [round(m.x, 4), round(m.z, 4), round(-m.y, 4)]


def apply_rig():
    """Move each moving part's origin to its hinge and record the axis."""
    out = {}
    for name, h in RIG.items():
        piv, to = h["pivot"], h["to"]
        ob = bpy.data.objects.get(name)
        if ob is not None:
            pm = to_model(piv)
            ob.data.transform(Matrix.Translation(-pm))
            ob.location = pm
        a = (to_model(to) - to_model(piv)).normalized()
        out[name] = {"kind": h["kind"], "pivot_gltf": to_gltf(piv),
                     "axis_gltf": [round(a.x, 4), round(a.z, 4), round(-a.y, 4)],
                     "limits_deg": h["limits_deg"]}
    return out


# ==========================================================================
# Separate parts
# ==========================================================================

HT_Y0, HT_Y1 = 1.20, 2.79  # stabilator root (inside the shelf edge) and tip
HT_ANHEDRAL = math.radians(10.0)


def build_stabilators(root):
    y0, y1, z0, x_te = HT_Y0, HT_Y1, -0.09, 13.86
    x_le_root = 11.93 - (1.255 - y0) * TAN_LE

    def p(x, y):
        return (x, y, z0 - (y - y0) * math.tan(HT_ANHEDRAL))

    le0, te0 = p(x_le_root, y0), p(x_te, y0)
    le1, te1 = p(x_le_root + (y1 - y0) * TAN_LE, y1), p(x_te, y1)
    nrm = (0, math.sin(HT_ANHEDRAL), math.cos(HT_ANHEDRAL))
    for side, sgn in (("r", 1), ("l", -1)):
        part = surface(le0, te0, le1, te1, nrm, 0.06, 0.035, nf=18, ns=8)
        if sgn < 0:
            part = mirror_y(part)
        ob = new_object(f"stabilator_{side}", root)
        build_mesh(ob, *part, ["paint_light"], smooth_angle=35)
        a, b = Vector(p(12.90, y0)), Vector(p(12.90, y1))
        a.y *= sgn
        b.y *= sgn
        RIG[ob.name] = {"kind": "stabilator", "pivot": list(a),
                        "to": list(b if sgn > 0 else 2 * a - b),
                        "limits_deg": [-25.0, 25.0]}


def build_ventrals(root):
    cant = math.radians(15.0)
    for side, sgn in (("r", 1), ("l", -1)):
        y, zr = 0.60 * sgn, -0.93
        out = Vector((0, math.sin(cant) * sgn, -math.cos(cant)))
        r0, r1 = Vector((10.23, y, zr)), Vector((11.58, y, zr))
        le1 = Vector((10.80, y, zr)) + out * 0.44
        te1 = Vector((11.55, y, zr)) + out * 0.44
        nrm = Vector((0, math.cos(cant), math.sin(cant) * sgn))
        part = surface(r0, r1, le1, te1, nrm, 0.06, nf=10, ns=4)
        ob = new_object(f"ventral_fin_{side}", root)
        build_mesh(ob, *part, ["paint_light"], smooth_angle=35)


def build_nozzle(root):
    x0 = X_FUS_END - 0.03
    ln = LEN_RADOME_TO_NOZZLE - x0
    n = 72

    def ring(t, r, ripple):
        out = []
        for k in range(n):
            a = 2 * math.pi * k / n
            rr = r * (1 + ripple * 0.010 * math.cos(18 * a) * min(1.0, t / 0.3))
            out.append((x0 + t, rr * math.cos(a), rr * math.sin(a)))
        return out

    rings = [ring(t, r, 1) for t, r in
             [(0.0, 0.555), (0.22, 0.55), (0.50, 0.52), (ln, 0.46)]]
    rings += [ring(t, r, 0) for t, r in
              [(ln - 0.01, 0.435), (0.60, 0.42), (0.20, 0.40)]]
    v, f, m = loft(rings, close_end=True,
                   ring_mats=lambda i, j: 0 if i < 3 else 1, cap_mats=(0, 1))
    ob = new_object("nozzle", root)
    build_mesh(ob, v, f, m, ["nozzle", "nozzle_inner"], smooth_angle=40)


def build_pitot(root):
    v, f, m = lathe([(-0.71, 0.0), (-0.69, 0.011), (-0.28, 0.015),
                     (-0.05, 0.028), (0.06, 0.03)],
                    (0, 0, Z_MID(0.0)), (1, 0, 0), n=12, close_start=False)
    ob = new_object("pitot", root)
    build_mesh(ob, v, f, m, ["pitot"])


def missile(cx, cy, cz, name, root, length=3.65, d=0.178):
    r = d / 2
    prof = [(0.0, 0.0), (0.06, r * 0.45), (0.18, r * 0.80), (0.35, r * 0.97),
            (0.50, r), (length - 0.05, r), (length, r * 0.85)]
    body = lathe(prof, (cx, cy, cz), (1, 0, 0), n=20, close_start=False)
    fins = []
    base = Vector((cx, cy, cz))
    for k in range(4):
        ang = math.pi / 4 + k * math.pi / 2
        dirv = Vector((0, math.cos(ang), math.sin(ang)))
        nrm = Vector((0, -math.sin(ang), math.cos(ang)))
        for (xr0, xr1, xt0, xt1, span) in ((1.35, 1.75, 1.60, 1.75, 0.12),
                                            (3.25, 3.62, 3.45, 3.62, 0.15)):
            fins.append(surface(base + Vector((xr0, 0, 0)) + dirv * r * 0.9,
                                base + Vector((xr1, 0, 0)) + dirv * r * 0.9,
                                base + Vector((xt0, 0, 0)) + dirv * (r + span),
                                base + Vector((xt1, 0, 0)) + dirv * (r + span),
                                nrm, 0.06, nf=4, ns=1))
    v, f, m = merge(body, *fins)
    ob = new_object(name, root)
    build_mesh(ob, v, f, [0] * len(f), ["missile"], smooth_angle=40)


def box(name, root, x0, x1, y0, y1, z0, z1, mat):
    verts = [(x, y, z) for x in (x0, x1) for y in (y0, y1) for z in (z0, z1)]
    faces = [[0, 1, 3, 2], [4, 6, 7, 5], [0, 4, 5, 1], [2, 3, 7, 6],
             [0, 2, 6, 4], [1, 5, 7, 3]]
    ob = new_object(name, root)
    build_mesh(ob, verts, faces, [0] * 6, [mat], smooth_angle=20)
    return ob


def build_tip_stations(root):
    x_le = wing_le(HALF_SPAN)
    for side, sgn in (("r", 1), ("l", -1)):
        y = (HALF_SPAN + 0.06) * sgn
        z = wing_point(HALF_SPAN, 0.5, True)[2] - 0.03
        box(f"launcher_{side}", root, x_le - 0.45, x_le + TIP_CHORD + 0.12,
            y - 0.045, y + 0.045, z - 0.09, z + 0.045, "paint_light")
        missile(x_le - 1.50, y, z - 0.17, f"aim120_tip_{side}", root)
        v, f, m = lathe([(0.0, 0.0), (0.03, 0.025), (0.07, 0.025)],
                        (x_le - 0.52, y, z), (1, 0, 0), n=10, close_start=False)
        ob = new_object(f"nav_light_{side}", root)
        build_mesh(ob, v, f, m, ["light_green" if sgn > 0 else "light_red"])


def wheel(name, centre, width, r_tyre, r_hub, root):
    hw = width / 2
    prof = []
    for i in range(11):
        a = -math.pi / 2 + math.pi * i / 10
        prof.append((hw * math.sin(a) * 0.95,
                     r_tyre - hw * 0.55 + hw * 0.55 * math.cos(a)))
    tyre = lathe(prof, centre, (0, 1, 0), n=36, close_start=False,
                 close_end=False)
    hub = lathe([(-hw * 0.8, 0.0), (-hw * 0.8, r_hub), (hw * 0.8, r_hub),
                 (hw * 0.8, 0.0)], centre, (0, 1, 0), n=24,
                close_start=False, close_end=False, mat=1)
    v, f, m = merge(tyre, hub)
    ob = new_object(name, root)
    build_mesh(ob, v, f, m, ["tyre", "gear_white"], smooth_angle=50)


def strut(name, top, bottom, r, root, mat="gear_white"):
    top, bottom = Vector(top), Vector(bottom)
    axis = bottom - top
    v, f, m = lathe([(0.0, r), (axis.length, r)], top, axis, n=14)
    ob = new_object(name, root)
    build_mesh(ob, v, f, m, [mat], smooth_angle=50)


def build_gear(root):
    r_nose = 0.23  # 18 x 5.5 tyre
    zc = Z_CONTACT_NOSE + r_nose
    strut("nose_strut", (NOSE_X, 0, TR_BOT(NOSE_X) + 0.04),
          (NOSE_X, 0, zc + 0.12), 0.055, root)
    strut("nose_oleo", (NOSE_X, 0, zc + 0.30), (NOSE_X + 0.05, 0, zc), 0.035,
          root, mat="chrome")
    for sgn in (1, -1):
        strut(f"nose_fork_{'r' if sgn > 0 else 'l'}",
              (NOSE_X + 0.05, 0.10 * sgn, zc + 0.18),
              (NOSE_X + 0.05, 0.10 * sgn, zc), 0.02, root)
    wheel("nose_wheel", (NOSE_X + 0.05, 0, zc), 0.14, r_nose, 0.11, root)
    r_main = 0.35  # 27.75 x 8.75 tyre
    zc = Z_CONTACT_MAIN + r_main
    for side, sgn in (("r", 1), ("l", -1)):
        hub = (MAIN_X, (MAIN_Y - 0.16) * sgn, zc)
        strut(f"main_strut_{side}", (MAIN_X - 0.15, 0.62 * sgn, -0.80), hub,
              0.07, root)
        strut(f"main_brace_{side}", (MAIN_X + 0.45, 0.60 * sgn, -0.85),
              (MAIN_X + 0.02, (MAIN_Y - 0.22) * sgn, zc + 0.35), 0.035, root)
        strut(f"main_axle_{side}", hub, (MAIN_X, (MAIN_Y + 0.02) * sgn, zc),
              0.04, root, mat="chrome")
        wheel(f"main_wheel_{side}", (MAIN_X, MAIN_Y * sgn, zc), 0.22, r_main,
              0.18, root)


def _sill_z(x):
    return Z_MID(x) + R_SILL(x) * (Z_SPINE(x) - Z_MID(x))


def build_cockpit(root):
    """Dark tub, seat and pilot so the canopy is not an empty shell."""
    rings = []
    x0, x1 = X_CAN0 + 0.05, X_CAN1 - 0.05
    for i in range(13):
        x = lerp(x0, x1, i / 12)
        ys, zs = Y_SILL(x) * 0.93, _sill_z(x) - 0.02
        fl = zs - 0.08 - 0.62 * smoothstep(X_CAN0, X_CAN0 + 0.9, x)
        rings.append([(x, ys, zs), (x, ys * 0.9, fl), (x, -ys * 0.9, fl),
                      (x, -ys, zs)])
    v, f, m = loft(rings, closed_ring=False, close_start=True, close_end=True)
    ob = new_object("cockpit_tub", root)
    build_mesh(ob, v, f, m, ["cockpit"], smooth_angle=30)
    xg = 3.05
    box("glare_shield", root, xg - 0.30, xg + 0.25, -0.27, 0.27,
        _sill_z(xg) - 0.12, _sill_z(xg) + 0.10, "cockpit")
    xs0 = 4.35
    zs0 = _sill_z(xs0)
    # seat back, reclined 30 degrees
    c, s = math.cos(math.radians(30)), math.sin(math.radians(30))
    verts = []
    for u in (-0.06, 0.06):
        for y in (-0.22, 0.22):
            for w in (-0.60, 0.42):
                verts.append((xs0 + 0.36 + u * c + w * s, y, zs0 - u * s + w * c))
    ob = new_object("seat", root)
    build_mesh(ob, verts, [[0, 1, 3, 2], [4, 6, 7, 5], [0, 4, 5, 1],
                           [2, 3, 7, 6], [0, 2, 6, 4], [1, 5, 7, 3]],
               [0] * 6, ["seat"], smooth_angle=20)
    v, f, m = lathe([(0.0, 0.0), (0.03, 0.08), (0.10, 0.125), (0.18, 0.12),
                     (0.24, 0.08), (0.26, 0.0)], (xs0 + 0.10, 0, zs0 + 0.08),
                    (0, 0, 1), n=20, close_start=False, close_end=False)
    ob = new_object("pilot_helmet", root)
    build_mesh(ob, v, f, m, ["helmet"])
    box("pilot_torso", root, xs0 - 0.02, xs0 + 0.26, -0.21, 0.21, zs0 - 0.50,
        zs0 + 0.10, "seat")


# ==========================================================================
# Scene, renders, export
# ==========================================================================


def build():
    bpy.ops.wm.read_factory_settings(use_empty=True)
    MATS.clear()
    RIG.clear()
    make_materials()
    root = bpy.data.objects.new("f16c", None)
    bpy.context.scene.collection.objects.link(root)
    cg, _ = build_airframe_cage()
    cage_to_objects(cg, root)
    build_stabilators(root)
    build_ventrals(root)
    build_nozzle(root)
    build_pitot(root)
    build_tip_stations(root)
    build_gear(root)
    build_cockpit(root)
    return root, apply_rig()


def stats():
    dg = bpy.context.evaluated_depsgraph_get()
    tris = 0
    for ob in bpy.data.objects:
        if ob.type == "MESH" and ob.name != "ground":
            ev = ob.evaluated_get(dg)
            me = ev.to_mesh()
            tris += sum(len(p.vertices) - 2 for p in me.polygons)
            ev.to_mesh_clear()
    return tris


def static_ground_z():
    """Ground height in the model frame once the root is pitched to rest."""
    y, z = MAIN_X - X_CG, Z_CONTACT_MAIN - Z_CG
    return -y * math.sin(GROUND_PITCH) + z * math.cos(GROUND_PITCH)


def setup_world(scene, sun_elev=38.0, sun_az=150.0, ground=True, ground_z=None):
    if ground_z is None:
        ground_z = static_ground_z()
    world = bpy.data.worlds.new("sky")
    scene.world = world
    world.use_nodes = True
    nt = world.node_tree
    bg = nt.nodes["Background"]
    sky = nt.nodes.new("ShaderNodeTexSky")
    for attr, val in (("sun_elevation", math.radians(sun_elev)),
                      ("sun_rotation", math.radians(sun_az))):
        if hasattr(sky, attr):
            setattr(sky, attr, val)
    nt.links.new(sky.outputs[0], bg.inputs[0])
    bg.inputs[1].default_value = 0.25
    if ground:
        bpy.ops.mesh.primitive_plane_add(size=600,
                                         location=(0, 0, ground_z))
        g = bpy.context.active_object
        g.name = "ground"
        gm = bpy.data.materials.new("concrete")
        gm.use_nodes = True
        b = gm.node_tree.nodes["Principled BSDF"]
        b.inputs["Base Color"].default_value = (0.22, 0.215, 0.20, 1)
        b.inputs["Roughness"].default_value = 0.9
        g.data.materials.append(gm)
    sun = bpy.data.lights.new("sun", "SUN")
    sun.energy = 3.0
    sun.angle = math.radians(0.6)
    so = bpy.data.objects.new("sun", sun)
    scene.collection.objects.link(so)
    so.rotation_euler = (math.radians(90 - sun_elev), 0,
                         math.radians(sun_az + 90))


VIEWS = {
    # perspective: (camera, target, lens mm); orthographic: (camera, Euler
    # degrees, ("ORTHO", width m)); all in the model frame
    "front34": ((-11.0, -14.0, 3.2), (0.0, -1.0, -0.4), 50),
    "rear34": ((10.5, 14.0, 4.5), (0.0, 0.5, -0.2), 50),
    "side": ((-24.0, -0.3, 0.6), (90.0, 0.0, -90.0), ("ORTHO", 17.0)),
    "top": ((0.0, -0.3, 30.0), (0.0, 0.0, -90.0), ("ORTHO", 17.0)),
    "bottom": ((0.0, -0.3, -30.0), (180.0, 0.0, 90.0), ("ORTHO", 17.0)),
    "front": ((0.0, -30.0, 0.4), (90.0, 0.0, 0.0), ("ORTHO", 11.0)),
    "front_tele": ((0.0, -60.0, -0.4), (0.0, 0.0, 0.3), 300),
    "low": ((-6.0, -11.0, -1.3), (0.0, 0.0, -0.4), 35),
    "cockpit": ((-3.2, -9.5, 2.0), (0.0, -3.4, 0.6), 60),
    "above": ((-9.0, -6.0, 9.0), (0.0, 0.3, -0.3), 40),
    "intake": ((-2.6, -9.6, -1.1), (0.0, -4.4, -0.7), 50),
    "chin": ((-7.0, -8.5, -0.2), (0.0, -3.6, -0.2), 85),
}


def render(out_dir, samples, res, gpu, views, ground=True):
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
    scene.render.resolution_x, scene.render.resolution_y = res
    scene.render.resolution_percentage = 100
    scene.view_settings.view_transform = "AgX"
    scene.view_settings.exposure = -1.0
    setup_world(scene, ground=ground)
    root = bpy.data.objects.get("f16c")
    if root is not None and ground:
        root.rotation_euler = (-GROUND_PITCH, 0.0, 0.0)  # rest on the gear
    cam = bpy.data.cameras.new("cam")
    co = bpy.data.objects.new("cam", cam)
    scene.collection.objects.link(co)
    scene.camera = co
    for name in views:
        loc, tgt, lens = VIEWS[name]
        co.location = loc
        if isinstance(lens, tuple):
            co.rotation_euler = [math.radians(a) for a in tgt]
            cam.type = "ORTHO"
            cam.ortho_scale = lens[1]
        else:
            d = Vector(tgt) - Vector(loc)
            co.rotation_euler = d.to_track_quat("-Z", "Y").to_euler()
            cam.type = "PERSP"
            cam.lens = lens
        cam.clip_start, cam.clip_end = 0.1, 2000
        scene.render.filepath = os.path.join(out_dir, f"{name}.png")
        bpy.ops.render.render(write_still=True)
        print(f"render: wrote {scene.render.filepath}")


def export(out_dir, rig):
    os.makedirs(out_dir, exist_ok=True)
    glb = os.path.join(out_dir, "f16c.glb")
    bpy.ops.export_scene.gltf(filepath=glb, export_format="GLB",
                              export_apply=True, export_yup=True)
    doc = {
        "model": "f16c.glb",
        "frame": "glTF: +Y up, nose toward +Z, origin at FM reference CG "
                 "(0.35 MAC). FM body axes (x fwd, y right, z down) = "
                 "(gz, -gx, -gy).",
        "length_overall_m": round(LEN_RADOME_TO_NOZZLE + 0.71, 3),
        "x_cg_station_m": round(X_CG, 4),
        "main_contact_y_gltf": round(Z_CONTACT_MAIN - Z_CG, 4),
        "nose_contact_y_gltf": round(Z_CONTACT_NOSE - Z_CG, 4),
        "static_pitch_deg": round(math.degrees(GROUND_PITCH), 3),
        "parts": rig,
    }
    with open(os.path.join(out_dir, "f16c_rig.json"), "w") as fh:
        json.dump(doc, fh, indent=2, sort_keys=True)
    bpy.ops.wm.save_as_mainfile(filepath=os.path.join(out_dir, "f16c.blend"))
    return glb


def parse_args(argv):
    if "--" in argv:
        argv = argv[argv.index("--") + 1:]
    elif bpy.app.background and any(a.endswith(".py") for a in argv):
        argv = []
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--out", default="build/f16")
    ap.add_argument("--render", action="store_true")
    ap.add_argument("--views", default=",".join(VIEWS))
    ap.add_argument("--samples", type=int, default=64)
    ap.add_argument("--res", default="1600x900")
    ap.add_argument("--gpu", action="store_true")
    ap.add_argument("--subdiv", type=int, default=2)
    ap.add_argument("--no-ground", action="store_true")
    return ap.parse_args(argv)


def main():
    global SUBDIV
    args = parse_args(sys.argv[1:])
    SUBDIV = args.subdiv
    _, rig = build()
    out = os.path.abspath(args.out)
    glb = export(out, rig)
    print(f"model: {stats()} triangles at subdivision {SUBDIV}, wrote {glb}")
    print(f"model: CG station {X_CG:.3f} m, MAC {MAC:.3f} m")
    if args.render:
        w, h = (int(v) for v in args.res.split("x"))
        render(out, args.samples, (w, h), args.gpu,
               [v for v in args.views.split(",") if v], not args.no_ground)


if __name__ == "__main__":
    main()
