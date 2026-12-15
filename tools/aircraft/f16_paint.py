# SPDX-License-Identifier: MIT
"""Procedural livery for the generated F-16C exterior.

Paints base colour, a panel-line height field and roughness for the texture
atlas laid out by f16_exterior.Atlas. Everything is drawn from the geometry
functions and from public descriptions of the USAF two-grey scheme (FS 36118
over FS 36270 and FS 36375); no image or texture from any other source is
used. numpy only, so it runs inside any Blender.
"""

import math

import numpy as np

# sRGB colours
FS36118 = (0.400, 0.420, 0.440)  # gunship grey: upper mid fuselage, wings
FS36270 = (0.500, 0.525, 0.540)  # medium grey: forward fuselage, fin
FS36375 = (0.615, 0.640, 0.650)  # light ghost grey: undersides
RADOME = (0.455, 0.470, 0.475)
MARKING = (0.25, 0.265, 0.28)  # low-visibility markings
FORMATION = (0.74, 0.76, 0.47)  # electroluminescent formation strips
METAL = (0.34, 0.32, 0.30)


class Canvas:
    def __init__(self, size):
        self.n = size
        self.base = np.zeros((size, size, 3), np.float32)
        self.height = np.zeros((size, size), np.float32)
        self.rough = np.full((size, size), 0.55, np.float32)

    # ---- primitives (pixel coordinates, y down) ---------------------------
    def _box(self, pts, pad):
        xs, ys = [p[0] for p in pts], [p[1] for p in pts]
        x0 = max(int(math.floor(min(xs) - pad)), 0)
        x1 = min(int(math.ceil(max(xs) + pad)) + 1, self.n)
        y0 = max(int(math.floor(min(ys) - pad)), 0)
        y1 = min(int(math.ceil(max(ys) + pad)) + 1, self.n)
        if x1 <= x0 or y1 <= y0:
            return None
        return x0, x1, y0, y1

    def stroke_mask(self, pts, width):
        """Coverage of a polyline of the given width; returns (box, mask)."""
        box = self._box(pts, width + 2)
        if box is None:
            return None, None
        x0, x1, y0, y1 = box
        mask = np.zeros((y1 - y0, x1 - x0), np.float32)
        for a, b in zip(pts[:-1], pts[1:]):
            sb = self._box([a, b], width + 2)
            if sb is None:
                continue
            sx0, sx1, sy0, sy1 = sb
            yy, xx = np.mgrid[sy0:sy1, sx0:sx1].astype(np.float32)
            dx, dy = b[0] - a[0], b[1] - a[1]
            l2 = dx * dx + dy * dy
            if l2 < 1e-9:
                t = np.zeros_like(xx)
            else:
                t = np.clip(((xx - a[0]) * dx + (yy - a[1]) * dy) / l2, 0, 1)
            d = np.hypot(xx - (a[0] + t * dx), yy - (a[1] + t * dy))
            cov = np.clip(width / 2 + 0.5 - d, 0, 1)
            sub = mask[sy0 - y0:sy1 - y0, sx0 - x0:sx1 - x0]
            np.maximum(sub, cov, out=sub)
        return box, mask

    def poly_mask(self, pts, feather=0.0):
        box = self._box(pts, feather * 3 + 2)
        if box is None:
            return None, None
        x0, x1, y0, y1 = box
        yy, xx = np.mgrid[y0:y1, x0:x1].astype(np.float32)
        yy += 0.5
        xx += 0.5
        inside = np.zeros(xx.shape, bool)
        n = len(pts)
        for i in range(n):
            (ax, ay), (bx, by) = pts[i], pts[(i + 1) % n]
            if abs(by - ay) < 1e-9:
                continue
            cond = (ay > yy) != (by > yy)
            xi = ax + (yy - ay) * (bx - ax) / (by - ay)
            inside ^= cond & (xx < xi)
        mask = inside.astype(np.float32)
        r = max(int(round(feather)), 1)
        mask = blur(mask, r)
        return box, mask

    def apply(self, box, mask, color=None, alpha=1.0, darken=None, groove=0.0,
              rough=None):
        if box is None:
            return
        x0, x1, y0, y1 = box
        m = mask * alpha
        if color is not None:
            sub = self.base[y0:y1, x0:x1]
            sub += (np.array(color, np.float32) - sub) * m[..., None]
        if darken is not None:
            self.base[y0:y1, x0:x1] *= (1.0 - (1.0 - darken) * m)[..., None]
        if groove:
            sub = self.height[y0:y1, x0:x1]
            np.minimum(sub, -groove * mask, out=sub)
        if rough is not None:
            sub = self.rough[y0:y1, x0:x1]
            sub += (rough - sub) * m

    def line(self, pts, width=1.5, **kw):
        box, mask = self.stroke_mask(pts, width)
        self.apply(box, mask, **kw)

    def poly(self, pts, feather=0.0, **kw):
        box, mask = self.poly_mask(pts, feather)
        self.apply(box, mask, **kw)


def blur(a, r):
    """Separable box blur, radius r pixels, applied twice."""
    if r < 1:
        return a
    k = 2 * r + 1
    for _ in range(2):
        for axis in (0, 1):
            pad = [(0, 0), (0, 0)]
            pad[axis] = (r + 1, r)
            c = np.cumsum(np.pad(a, pad, mode="edge"), axis=axis, dtype=np.float32)
            if axis == 0:
                a = (c[k:] - c[:-k]) / k
            else:
                a = (c[:, k:] - c[:, :-k]) / k
    return a


def value_noise(n, cell, rng):
    """Smooth value noise in 0..1, bilinear from a coarse random grid."""
    g = int(math.ceil(n / cell)) + 2
    grid = rng.random((g, g), dtype=np.float32)
    idx = np.arange(n, dtype=np.float32) / cell
    i0 = idx.astype(np.int32)
    f = idx - i0
    f = f * f * (3 - 2 * f)
    rows = grid[i0][:, i0] * (1 - f)[None, :] + grid[i0][:, i0 + 1] * f[None, :]
    rows1 = grid[i0 + 1][:, i0] * (1 - f)[None, :] + grid[i0 + 1][:, i0 + 1] * f[None, :]
    return rows * (1 - f)[:, None] + rows1 * f[:, None]


# Stroke font on a 4 x 6 grid (x right, y up), for tail codes and serials.
GLYPHS = {
    "A": [[(0, 0), (2, 6), (4, 0)], [(0.8, 2.2), (3.2, 2.2)]],
    "F": [[(0, 0), (0, 6), (4, 6)], [(0, 3.2), (3, 3.2)]],
    "W": [[(0, 6), (1, 0), (2, 4.2), (3, 0), (4, 6)]],
    "N": [[(0, 0), (0, 6), (4, 0), (4, 6)]],
    "V": [[(0, 6), (2, 0), (4, 6)]],
    "0": [[(0.6, 0), (3.4, 0), (4, 0.8), (4, 5.2), (3.4, 6), (0.6, 6), (0, 5.2),
           (0, 0.8), (0.6, 0)]],
    "1": [[(1, 4.8), (2.2, 6), (2.2, 0)], [(1, 0), (3.4, 0)]],
    "2": [[(0, 5), (0.8, 6), (3.2, 6), (4, 5), (4, 3.6), (0, 0), (4, 0)]],
    "3": [[(0, 5.2), (0.8, 6), (3.2, 6), (4, 5.2), (4, 3.8), (3.2, 3.1), (1.5, 3.1)],
          [(3.2, 3.1), (4, 2.4), (4, 0.8), (3.2, 0), (0.8, 0), (0, 0.8)]],
    "4": [[(3, 0), (3, 6), (0, 1.8), (4, 1.8)]],
    "5": [[(4, 6), (0, 6), (0, 3.4), (3, 3.4), (4, 2.6), (4, 0.8), (3.2, 0),
           (0.8, 0), (0, 0.8)]],
    "6": [[(3.6, 6), (1, 6), (0, 5), (0, 0.8), (0.8, 0), (3.2, 0), (4, 0.8),
           (4, 2.6), (3.2, 3.4), (0, 3.4)]],
    "7": [[(0, 6), (4, 6), (1.6, 0)]],
    "8": [[(0.8, 3.1), (0, 3.9), (0, 5.2), (0.8, 6), (3.2, 6), (4, 5.2), (4, 3.9),
           (3.2, 3.1), (0.8, 3.1), (0, 2.3), (0, 0.8), (0.8, 0), (3.2, 0),
           (4, 0.8), (4, 2.3), (3.2, 3.1)]],
    "9": [[(0.4, 0), (3, 0), (4, 1), (4, 5.2), (3.2, 6), (0.8, 6), (0, 5.2),
           (0, 3.4), (0.8, 2.6), (4, 2.6)]],
    " ": [],
}


def text_strokes(s, x, z, height, gap=0.28):
    """Polylines for s with its lower-left corner at (x, z)."""
    u = height / 6.0
    out = []
    for ch in s:
        for pl in GLYPHS.get(ch, []):
            out.append([(x + px * u, z + py * u) for px, py in pl])
        x += (4 + 6 * gap) * u
    return out


def star_and_bar(r):
    """Outline polylines of the national insignia, star radius r, centred,
    in (along, up) coordinates."""
    out = []
    circle = [(r * math.cos(2 * math.pi * i / 40), r * math.sin(2 * math.pi * i / 40))
              for i in range(41)]
    out.append(circle)
    star = []
    for i in range(11):
        a = math.pi / 2 + i * math.pi / 5
        rr = r * (0.96 if i % 2 == 0 else 0.37)
        star.append((rr * math.cos(a), rr * math.sin(a)))
    out.append(star)
    for s in (1, -1):
        out.append([(s * r * 0.97, r * 0.25), (s * r * 2.0, r * 0.25),
                    (s * r * 2.0, -r * 0.25), (s * r * 0.97, -r * 0.25)])
    return out


def paint(G, atlas, size, tail_code="WA", serial="91 412", seed=16):
    """Paint the atlas. G is the f16_exterior module, atlas its Atlas.
    Returns (base sRGB HxWx3, normal HxWx3 in 0..1, orm HxWx3), rows top-down.
    """
    cv = Canvas(size)
    s = size / atlas.size_m
    lw = max(1.0, 0.005 * s)  # panel line width in pixels, about 5 mm

    def px(m):
        return (m[0] * s, m[1] * s)

    def top(x, v):
        return px(atlas.top_m(x, v))

    def bot(x, v):
        return px(atlas.bot_m(x, v))

    # ---- base colours ----------------------------------------------------
    yy, xx = np.mgrid[0:size, 0:size].astype(np.float32)
    xm = xx / s - atlas.x0  # station
    ym = yy / s
    v_top = np.abs(atlas.h_top - ym)
    is_bot = ym > atlas.bot_y0 - 0.5 * atlas.margin

    def sstep(a, b, x):
        t = np.clip((x - a) / (b - a), 0, 1)
        return t * t * (3 - 2 * t)

    rng = np.random.default_rng(seed)
    wob = (value_noise(size, 0.55 * s, rng) - 0.5) * 0.16  # hand-sprayed edge
    dark = sstep(-0.11, 0.11, xm - (5.35 + 0.75 * np.minimum(v_top, 1.6)) + wob)
    col = np.empty((size, size, 3), np.float32)
    for c in range(3):
        col[..., c] = FS36270[c] + (FS36118[c] - FS36270[c]) * dark
        col[..., c] = np.where(is_bot, FS36375[c], col[..., c])
    rad = 1.0 - sstep(G.X_RADOME - 0.004, G.X_RADOME + 0.004, xm)
    for c in range(3):
        col[..., c] += (RADOME[c] - col[..., c]) * rad
    cv.base[:] = col
    cv.rough[:] = 0.52 + 0.10 * (1 - dark) * (~is_bot)
    cv.rough[:] = np.where(rad > 0.5, 0.42, cv.rough)
    del col, dark, rad, wob

    # fin islands: medium grey, dielectric tip cap
    for side in (1, -1):
        def fin(x, z, side=side):
            return px(atlas.fin_m(x, z, side))
        cv.poly([fin(10.7, 0.8), fin(14.9, 0.8), fin(14.9, 3.3), fin(10.7, 3.3)],
                color=FS36270)
        zt = G.FIN_Z1 - 0.13
        cv.poly([fin(G.fin_le(zt) - 0.2, zt), fin(14.9, zt), fin(14.9, 3.3),
                 fin(G.fin_le(zt) - 0.2, 3.3)], color=RADOME, rough=0.42)
        cv.line([fin(G.fin_le(zt) - 0.2, zt), fin(14.9, zt)], lw, darken=0.7,
                groove=1.0)
    # slot swatch
    sw = atlas.swatch_m
    cv.poly([px((sw[0] - 0.12, sw[1] - 0.12)), px((sw[0] + 0.12, sw[1] - 0.12)),
             px((sw[0] + 0.12, sw[1] + 0.12)), px((sw[0] - 0.12, sw[1] + 0.12))],
            color=FS36375)

    # ---- helpers in aircraft coordinates ---------------------------------
    def plan_top(x, y):
        return top(x, G.v_top(x, y))

    def plan_bot(x, y):
        return bot(x, G.v_bot(x, y))

    def side_top(x, z, side):
        return top(x, side * G.v_top_z(x, z))

    def seg(fn, a, b, n=None):
        """Polyline through fn between a and b, subdivided so it follows
        the unrolled surface."""
        n = n or max(2, int(math.dist(a, b) / 0.06))
        return [fn(a[0] + (b[0] - a[0]) * i / n, a[1] + (b[1] - a[1]) * i / n)
                for i in range(n + 1)]

    def pline(fn, pts, w=1.0, **kw):
        out = []
        for a, b in zip(pts[:-1], pts[1:]):
            sg = seg(fn, a, b)
            out += sg if not out else sg[1:]
        kw.setdefault("darken", 0.80)
        kw.setdefault("groove", 1.0)
        cv.line(out, lw * w, **kw)

    def rect(fn, x0, x1, y0, y1, **kw):
        pline(fn, [(x0, y0), (x1, y0), (x1, y1), (x0, y1), (x0, y0)], **kw)

    def wing_pt(y, f):
        return (G.wing_le(y) + f * G.wing_chord(y), y)

    # ---- upper fuselage --------------------------------------------------
    def frame_top(x, ymax=None, w=1.0):
        yu = G.ring_edge_y(x)[0]
        ym_ = yu if ymax is None else min(ymax, yu)
        pline(plan_top, [(x, -ym_), (x, ym_)], w)

    frame_top(G.X_RADOME, w=1.4)
    for x in (0.55, 1.95, 2.34):
        frame_top(x)
    for x in (6.02, 6.55, 7.25, 8.05, 8.85, 9.65, 10.45):
        frame_top(x, 1.18 if G.X_LEXJ - 0.4 < x < G.X_TE else None)
    for x in (11.25, 12.05, 12.55, 13.12, 13.40):
        frame_top(x)
    for sgn in (1, -1):
        pline(plan_top, [(6.02, 0.33 * sgn), (11.2, 0.36 * sgn)])
        pline(plan_top, [(6.3, 0.78 * sgn), (13.12, 0.80 * sgn)])
        pline(plan_top, [(5.3, 0.95 * sgn), (6.3, 1.16 * sgn), (10.45, 1.18 * sgn)])
        # leading-edge extension skin joint, parallel to its edge
        pline(plan_top, [(x, (G.Y_EDGE(x) - 0.14) * sgn)
                         for x in (3.3, 3.9, 4.5, 5.1, 5.7, 6.3, 6.9)])
        # speed brakes on the aft shelf
        rect(plan_top, 12.60, 13.38, 0.84 * sgn, 1.22 * sgn, w=1.2)
        # access panels along the spine side
        for xa, xb in ((6.65, 7.15), (7.35, 7.95), (8.15, 8.75), (8.95, 9.55)):
            rect(plan_top, xa, xb, 0.42 * sgn, 0.72 * sgn, w=0.8)
        for xa, xb in ((11.35, 11.95), (12.15, 12.5)):
            rect(plan_top, xa, xb, 0.45 * sgn, 0.74 * sgn, w=0.8)
        # formation strips: forward fuselage, aft fuselage
        for xa, xb, dz in ((2.55, 3.15, 0.20), (11.55, 12.20, 0.16)):
            pts = [side_top(xa + (xb - xa) * i / 8, G.Z_MID(xa) + dz + h, sgn)
                   for h in (0.0, 0.055) for i in (range(9) if h == 0 else range(8, -1, -1))]
            cv.poly(pts, color=FORMATION, rough=0.3)
    # air refuelling receptacle and slipway on the spine
    rect(plan_top, 7.42, 7.98, -0.13, 0.13, w=1.2)
    pline(plan_top, [(7.98, -0.13), (8.6, -0.05)], 0.8)
    pline(plan_top, [(7.98, 0.13), (8.6, 0.05)], 0.8)
    # gun port and blast panel on the left leading-edge extension root
    gp = [side_top(4.30 + 0.72 * i / 10, G.Z_MID(4.5) + 0.30 + h, -1)
          for h in (0.0, 0.075) for i in (range(11) if h == 0 else range(10, -1, -1))]
    cv.poly(gp, feather=1.0, color=(0.05, 0.05, 0.05), rough=0.7)
    cv.poly(gp, feather=0.045 * s, color=(0.16, 0.16, 0.16), alpha=0.5)
    pline(lambda x, z: side_top(x, z, -1),
          [(4.05, G.Z_MID(4.5) + 0.20), (5.6, G.Z_MID(4.5) + 0.20),
           (5.6, G.Z_MID(4.5) + 0.48), (4.05, G.Z_MID(4.5) + 0.48),
           (4.05, G.Z_MID(4.5) + 0.20)], color=METAL, darken=0.8)

    # ---- wings (both surfaces) -------------------------------------------
    for fn in (plan_top, plan_bot):
        for sgn in (1, -1):
            y0 = 1.62
            for f in (0.30, 0.44, 0.58):
                pline(fn, [(wing_pt(y, f)[0], y * sgn) for y in (y0, 2.6, 3.6, 4.5)])
            for y in (1.80, 2.42, 3.05, 3.60, 3.99, 4.32):
                a, b = wing_pt(y, 0.20), wing_pt(y, 0.725)
                pline(fn, [(a[0], y * sgn), (b[0], y * sgn)])
            for y in (2.1, 2.9):  # flaperon ribs
                a, b = wing_pt(y, 0.76), wing_pt(y, 0.995)
                pline(fn, [(a[0], y * sgn), (b[0], y * sgn)], 0.8)
            for y in (2.3, 3.2, 4.0):  # leading-edge flap ribs
                a, b = wing_pt(y, 0.01), wing_pt(y, 0.17)
                pline(fn, [(a[0], y * sgn), (b[0], y * sgn)], 0.8)
            # fuel and actuator access panels
            for (ya, yb, fa, fb) in ((2.0, 2.35, 0.47, 0.56), (2.6, 2.9, 0.33, 0.41),
                                     (3.2, 3.5, 0.47, 0.56)):
                pts = [wing_pt(ya, fa), wing_pt(yb, fa), wing_pt(yb, fb),
                       wing_pt(ya, fb), wing_pt(ya, fa)]
                pline(fn, [(q[0], q[1] * sgn) for q in pts], 0.8)
    for sgn in (1, -1):  # wing-tip formation strips, upper surface
        y = G.HALF_SPAN - 0.20
        a, b = wing_pt(y, 0.30), wing_pt(y, 0.78)
        cv.poly([plan_top(a[0], y * sgn), plan_top(b[0], y * sgn),
                 plan_top(b[0], (y + 0.06) * sgn), plan_top(a[0], (y + 0.06) * sgn)],
                color=FORMATION, rough=0.3)

    # ---- stabilators -------------------------------------------------------
    for sgn in (1, -1):
        for fnm in (atlas.stab_top_m, atlas.stab_bot_m):
            def st(x, y, fnm=fnm):
                return px(fnm(x, y))
            for y in (1.7, 2.25):
                xl = G.stab_le(y)
                pline(st, [(xl + 0.05, y * sgn), (13.82, y * sgn)], 0.8)
            pline(st, [(G.stab_le(1.3) + 0.45, 1.3 * sgn), (G.stab_le(2.7) + 0.22, 2.7 * sgn)])

    # ---- underside ---------------------------------------------------------
    def frame_bot(x, w=1.0):
        yl = G.ring_edge_y(x)[1]
        pline(plan_bot, [(x, 0.0), (x, yl)], w)

    frame_bot(G.X_RADOME, 1.4)
    for x in (0.55, 1.95, 2.60, 3.30, 5.20, 5.95, 6.75, 7.55, 8.35, 9.75, 10.55,
              11.35, 12.15, 12.9, 13.35):
        frame_bot(x)
    pline(plan_bot, [(4.6, 0.36), (10.6, 0.36)])
    # nose gear doors and main gear doors (closed outlines)
    rect(plan_bot, G.NOSE_X - 0.55, G.NOSE_X + 0.75, 0.0, 0.19, w=1.3)
    pline(plan_bot, [(G.MAIN_X - 1.1, 0.30), (G.MAIN_X + 0.35, 0.30),
                     (G.MAIN_X + 0.35, 0.80), (G.MAIN_X - 1.1, 0.80),
                     (G.MAIN_X - 1.1, 0.30)], 1.3)
    rect(plan_bot, 6.2, 7.4, 0.0, 0.30, w=0.9)  # centreline bay door
    rect(plan_bot, 10.8, 11.6, 0.0, 0.33, w=0.9)  # engine access

    # ---- fin ----------------------------------------------------------------
    for side in (1, -1):
        def fin(x, z, side=side):
            return px(atlas.fin_m(x, z, side))

        def finf(z, f):
            return (G.fin_le(z) + f * G.fin_chord(z), z)

        for f in (0.22, 0.45):
            pline(fin, [finf(1.25, f), finf(3.0, f)])
        for z in (1.72, 2.2, 2.62):
            pline(fin, [finf(z, 0.03), finf(z, 0.66)])
        for z in (1.95, 2.45):
            pline(fin, [finf(z, 0.73), finf(z, 0.99)], 0.8)
        # fin base: actuator and chute housing panels
        pline(fin, [(11.3, 1.12), (14.3, 1.12)])
        for x in (11.9, 12.6, 13.3, 13.9):
            pline(fin, [(x, 0.72), (x, 1.12)])
        # formation strip near the tip
        za = 2.74
        cv.poly([fin(*finf(za, 0.20)), fin(*finf(za, 0.62)), fin(*finf(za + 0.055, 0.62)),
                 fin(*finf(za + 0.055, 0.20))], color=FORMATION, rough=0.3)
        # tail code and serial; mirrored on the right so it reads nose-first
        h = 0.46
        xc = finf(1.95, 0.40)[0]
        wd = len(tail_code) * (4 + 6 * 0.28) * h / 6
        for pl in text_strokes(tail_code, 0.0, 0.0, h):
            pts = [fin(xc + side * (-(q[0] - wd / 2)), 1.78 + q[1]) for q in pl]
            cv.line(pts, 0.085 * s, color=MARKING)
        h2 = 0.17
        txt = "AF " + serial
        wd = len(txt) * (4 + 6 * 0.28) * h2 / 6
        for pl in text_strokes(txt, 0.0, 0.0, h2):
            pts = [fin(xc + side * (-(q[0] - wd / 2)), 1.50 + q[1]) for q in pl]
            cv.line(pts, 0.03 * s, color=MARKING)

    # ---- national insignia ---------------------------------------------------
    for sgn in (1, -1):  # aft fuselage sides
        for pl in star_and_bar(0.19):
            pts = [side_top(11.05 + sgn * -q[0], G.Z_MID(11.0) + 0.36 + q[1], sgn)
                   for q in pl]
            cv.line(pts + pts[:1], 0.022 * s, color=MARKING)
    for pl in star_and_bar(0.30):  # upper left wing, star pointing forward
        pts = [plan_top(9.25 - q[1], -(2.95 + q[0])) for q in pl]
        cv.line(pts + pts[:1], 0.03 * s, color=MARKING)

    # ---- weathering ------------------------------------------------------------
    n1 = value_noise(size, 0.9 * s, rng)
    n2 = value_noise(size, 0.12 * s, rng)
    n3 = value_noise(size, 0.02 * s, rng)
    grime = blur(np.clip(-cv.height, 0, 1), max(int(0.012 * s), 1))
    shade = 1.0 + 0.07 * (n1 - 0.5) + 0.05 * (n2 - 0.5) + 0.03 * (n3 - 0.5)
    shade *= 1.0 - 0.14 * np.clip(grime * 2.5, 0, 1) * (0.4 + 0.6 * n2)
    # streaks running aft from the panel lines
    k = max(int(0.10 * s), 2)
    streak = np.clip(-cv.height, 0, 1)
    c = np.cumsum(np.pad(streak, ((0, 0), (k, 0))), axis=1, dtype=np.float32)
    streak = (c[:, k:] - c[:, :-k]) / k
    shade *= 1.0 - 0.10 * np.clip(streak * 3, 0, 1) * n2
    cv.base *= shade[..., None]
    cv.rough += 0.10 * (n2 - 0.5) + 0.12 * np.clip(grime * 2.5, 0, 1)
    np.clip(cv.base, 0, 1, out=cv.base)
    np.clip(cv.rough, 0.05, 1, out=cv.rough)

    # ---- normal map from the groove height ------------------------------------
    h = blur(cv.height, 1) * 1.8
    gx = np.zeros_like(h)
    gy = np.zeros_like(h)
    gx[:, 1:-1] = (h[:, 2:] - h[:, :-2]) * 0.5
    gy[1:-1, :] = (h[2:, :] - h[:-2, :]) * 0.5
    nz = 1.0 / np.sqrt(gx * gx + gy * gy + 1.0)
    normal = np.empty((size, size, 3), np.float32)
    normal[..., 0] = 0.5 - 0.5 * gx * nz
    normal[..., 1] = 0.5 + 0.5 * gy * nz  # image y is down, tangent V is up
    normal[..., 2] = 0.5 + 0.5 * nz
    orm = np.empty((size, size, 3), np.float32)
    orm[..., 0] = 1.0
    orm[..., 1] = cv.rough
    orm[..., 2] = 0.0
    return cv.base, normal, orm
