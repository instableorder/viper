"""Page images and cell segmentation for the scanned TP-1538 printout.

The Table III pages are line-printer output, scanned, some upside down. Every
value is printed as [-][d].ddddd in one monospace font, so each value is one
cluster of glyphs on the page. This module finds those clusters (cells),
assembles them into the printed grid, and cuts each cell into a sign, a dot
position and digit glyphs for the classifier in glyphs.py.
"""
from __future__ import annotations

import subprocess
from dataclasses import dataclass, field
from pathlib import Path

import cv2
import numpy as np

DPI = 300
THIN = 5          # strokes thinner than this (px) are guide lines, not a minus
PITCH = 23.5      # character pitch of the printout at DPI, in pixels


def render(pdf: Path, page: int, cache: Path) -> Path:
    """Render one PDF page (1-based) to a greyscale PNG at DPI, cached."""
    cache.mkdir(parents=True, exist_ok=True)
    out = cache / f"p{page:03d}.png"
    if not out.exists():
        stem = cache / f"tmp{page:03d}"
        subprocess.run(
            ["pdftoppm", "-r", str(DPI), "-gray", "-png", "-singlefile",
             "-f", str(page), "-l", str(page), str(pdf), str(stem)],
            check=True)
        Path(f"{stem}.png").rename(out)
    return out


def load(png: Path, rotation: int) -> tuple[np.ndarray, np.ndarray]:
    """Grey image upright, and its ink mask (255 = ink)."""
    img = cv2.imread(str(png), cv2.IMREAD_GRAYSCALE)
    if rotation == 180:
        img = cv2.rotate(img, cv2.ROTATE_180)
    elif rotation != 0:
        raise ValueError(f"unsupported rotation {rotation}")
    angle = skew_angle(img)
    if abs(angle) > 0.02:
        h, w = img.shape
        rot = cv2.getRotationMatrix2D((w / 2, h / 2), angle, 1.0)
        img = cv2.warpAffine(img, rot, (w, h), flags=cv2.INTER_LINEAR,
                             borderMode=cv2.BORDER_CONSTANT, borderValue=255)
    _, ink = cv2.threshold(img, 0, 255, cv2.THRESH_BINARY_INV + cv2.THRESH_OTSU)
    return img, remove_rules(ink)


def remove_rules(ink: np.ndarray) -> np.ndarray:
    """Erase hand-ruled guide lines drawn along some printed rows.

    A rule is a horizontal run longer than any glyph stroke (the minus is
    under one pitch wide). Erasing it leaves small gaps in the digits it
    crossed; a short vertical closing bridges them.
    """
    rule = cv2.morphologyEx(ink, cv2.MORPH_OPEN,
                            cv2.getStructuringElement(cv2.MORPH_RECT, (int(2 * PITCH), 1)))
    rule = cv2.dilate(rule, cv2.getStructuringElement(cv2.MORPH_RECT, (1, 3)))
    if not rule.any():
        return ink
    clean = cv2.bitwise_and(ink, cv2.bitwise_not(rule))
    closed = cv2.morphologyEx(clean, cv2.MORPH_CLOSE,
                              cv2.getStructuringElement(cv2.MORPH_RECT, (1, 7)))
    # only bridge where the rule was, keep the rest of the page untouched
    band = cv2.dilate(rule, cv2.getStructuringElement(cv2.MORPH_RECT, (1, 9)))
    return np.where(band > 0, closed, clean).astype(np.uint8)


def skew_angle(img: np.ndarray) -> float:
    """Rotation (deg) that makes the printed rows horizontal.

    Projection-profile search: the row sums of the ink are sharpest when the
    lines are level. The page border (scanner shadow) is cut away first.
    """
    h, w = img.shape
    small = cv2.resize(img[h // 10: h - h // 10, w // 8: w - w // 8], None, fx=0.5, fy=0.5)
    _, ink = cv2.threshold(small, 0, 255, cv2.THRESH_BINARY_INV + cv2.THRESH_OTSU)
    sh, sw = ink.shape
    best, best_a = -1.0, 0.0
    for a in np.arange(-6.0, 6.01, 0.1):
        m = cv2.getRotationMatrix2D((sw / 2, sh / 2), a, 1.0)
        r = cv2.warpAffine(ink, m, (sw, sh), flags=cv2.INTER_NEAREST)
        score = float(np.var(r.sum(axis=1, dtype=np.float64)))
        if score > best:
            best, best_a = score, float(a)
    # refine
    for a in np.arange(best_a - 0.1, best_a + 0.101, 0.02):
        m = cv2.getRotationMatrix2D((sw / 2, sh / 2), a, 1.0)
        r = cv2.warpAffine(ink, m, (sw, sh), flags=cv2.INTER_NEAREST)
        score = float(np.var(r.sum(axis=1, dtype=np.float64)))
        if score > best:
            best, best_a = score, float(a)
    return best_a


@dataclass
class Box:
    x: int
    y: int
    w: int
    h: int

    @property
    def cx(self) -> float:
        return self.x + self.w / 2

    @property
    def cy(self) -> float:
        return self.y + self.h / 2


def find_boxes(ink: np.ndarray, min_w: int = 120) -> list[Box]:
    """Clusters of glyphs that look like printed numbers.

    Thin horizontal rules and dotted guide lines that some pages carry are
    removed first (vertical opening), so they cannot bridge neighbouring
    numbers. Glyphs closer than about one character are joined into a box.
    """
    body = cv2.morphologyEx(ink, cv2.MORPH_OPEN,
                            cv2.getStructuringElement(cv2.MORPH_RECT, (1, 7)))
    joined = cv2.dilate(body, cv2.getStructuringElement(cv2.MORPH_RECT, (25, 3)))
    n, _, stats, _ = cv2.connectedComponentsWithStats(joined)
    out = []
    for s in stats[1:]:
        x, y, w, h = (int(v) for v in s[:4])
        if 15 < h < 60 and w >= min_w:
            out.append(Box(x, y, w, h))
    return out


def columns(boxes: list[Box], gap: float = 60.0) -> list[list[Box]]:
    """Group boxes into printed columns by x centre, each sorted top to bottom.

    Column membership by x is robust against the slight skew of the scans,
    where a printed row drifts by a few pixels across the page.
    """
    xs = sorted(boxes, key=lambda b: b.cx)
    cols: list[list[Box]] = []
    for b in xs:
        if cols and b.cx - np.mean([c.cx for c in cols[-1]]) < gap:
            cols[-1].append(b)
        else:
            cols.append([b])
    return [sorted(c, key=lambda b: b.y) for c in cols]


@dataclass
class Cell:
    box: Box
    minus: bool
    dot_x: float | None          # x of the decimal point inside the cell crop
    digits: list[tuple[float, np.ndarray]] = field(default_factory=list)  # (x centre, glyph mask)


def cut(ink: np.ndarray, box: Box, pad: int = 4) -> Cell:
    """Split one number into minus sign, decimal point and digit glyphs."""
    y0, x0 = max(box.y - pad, 0), max(box.x - pad, 0)
    crop = ink[y0:box.y + box.h + pad, x0:box.x + box.w + pad]
    n, lab, st, _ = cv2.connectedComponentsWithStats(crop)
    comps = [(st[i], i) for i in range(1, n) if st[i][4] >= 4]
    big = max(s[3] for s, _ in comps)
    tall = sorted([(s, i) for s, i in comps if s[3] > 0.55 * big], key=lambda t: t[0][0])
    small = [(s, i) for s, i in comps if s[3] <= 0.55 * big]
    top = min(s[1] for s, _ in tall)
    bot = max(s[1] + s[3] for s, _ in tall)
    mid = (top + bot) / 2

    groups: list[list] = []          # [x0, x1, [component ids]]
    for s, i in tall:
        if groups and s[0] < groups[-1][1] - 3:
            groups[-1][1] = max(groups[-1][1], s[0] + s[2])
            groups[-1][2].append(i)
        else:
            groups.append([s[0], s[0] + s[2], [i]])

    minus = False
    dot = None
    if not groups:
        return Cell(box, False, None)
    # character slots are counted from the last digit at the printer pitch:
    # 0-4 decimals, 5 the point, 6+ integer digits or the minus sign
    x_last = (groups[-1][0] + groups[-1][1]) / 2
    for s, i in sorted(small, key=lambda t: t[0][0]):
        cx, cy = s[0] + s[2] / 2, s[1] + s[3] / 2
        if s[1] + s[3] < top + 4 and s[3] < 0.3 * big:
            continue                                  # printer overstrike mark above a digit
        if s[3] < THIN:
            continue                                  # dotted guide line through the row
        inside = [g for g in groups if g[0] + 2 <= cx <= g[1] - 2]
        if inside and s[3] < 0.3 * big and s[2] < 0.5 * (inside[0][1] - inside[0][0]):
            inside[0][2].append(i)                    # broken piece of a digit
            continue
        slot = int(round((x_last - cx) / PITCH))
        if s[2] > 1.25 * PITCH and abs(cy - mid) < 0.35 * big:
            minus = True                              # minus fused with the point
            dot = s[0] + s[2] - 0.25 * PITCH
        elif slot == 5:
            dot = cx
        elif slot >= 6 and s[2] > 1.3 * s[3] and s[2] >= 14 and abs(cy - mid) < 0.35 * big:
            minus = True
    cell = Cell(box, minus, dot)
    for g in groups:
        m = np.isin(lab, g[2]).astype(np.uint8) * 255
        ys, xs = np.nonzero(m)
        gx0, gx1 = xs.min(), xs.max() + 1
        # Touching glyphs (smudged ink, guide lines) form one wide group:
        # split it at the fixed character pitch of the printer.
        k = max(1, int(round((gx1 - gx0) / PITCH)))
        for j in range(k):
            a = gx0 + (gx1 - gx0) * j // k
            b = gx0 + (gx1 - gx0) * (j + 1) // k
            piece = m[top:bot, a:b]
            cols = np.nonzero(piece.any(axis=0))[0]
            if cols.size == 0:
                continue
            piece = piece[:, cols[0]:cols[-1] + 1]
            cell.digits.append((a + (cols[0] + cols[-1]) / 2, piece))
    return cell


@dataclass
class Grid:
    rows: list[float]                       # y of each printed row
    cols: list[float]                       # x of each printed column
    cells: dict[tuple[int, int], Box]       # (row, col) -> box
    extras: list[Box]                       # boxes that fit no slot


def grid(boxes: list[Box], min_row: int = 4, min_col: int = 4) -> Grid:
    """Assign number boxes to printed rows and columns.

    Rows: y clusters with at least min_row members (title and stray marks
    drop out). Columns: x clusters with at least min_col members. A residual
    skew is removed by fitting y = row_y + b * x over all members first.
    """
    cols0 = [c for c in columns(boxes) if len(c) >= min_col]
    members = [b for c in cols0 for b in c]
    # residual skew: within each column, consecutive boxes are rows; fit slope
    # of y against x by comparing columns' y sequences is fragile, so estimate
    # it from boxes that share a row with their right neighbour column.
    slope = 0.0
    if len(cols0) > 1:
        diffs = []
        for a, b in zip(cols0, cols0[1:]):
            for ba in a:
                near = min(b, key=lambda t: abs(t.cy - ba.cy))
                if abs(near.cy - ba.cy) < 12:
                    diffs.append((near.cy - ba.cy) / (near.cx - ba.cx))
        if diffs:
            slope = float(np.median(diffs))
    ys = sorted((b.cy - slope * b.cx, i) for i, b in enumerate(members))
    clusters: list[list[tuple[float, int]]] = []
    for y, i in ys:
        if clusters and y - clusters[-1][-1][0] < 14:
            clusters[-1].append((y, i))
        else:
            clusters.append([(y, i)])
    rows = [c for c in clusters if len(c) >= min_row]
    row_y = [float(np.mean([y for y, _ in c])) for c in rows]
    col_x = [float(np.median([b.cx for b in c])) for c in cols0]
    cells: dict[tuple[int, int], Box] = {}
    extras: list[Box] = []
    for b in boxes:
        y = b.cy - slope * b.cx
        r = int(np.argmin([abs(y - ry) for ry in row_y])) if row_y else -1
        c = int(np.argmin([abs(b.cx - cx) for cx in col_x])) if col_x else -1
        if r < 0 or c < 0 or abs(y - row_y[r]) > 12 or abs(b.cx - col_x[c]) > 50:
            extras.append(b)
        elif (r, c) in cells:
            extras.append(b)
        else:
            cells[(r, c)] = b
    return Grid(row_y, col_x, cells, extras)
