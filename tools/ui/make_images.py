#!/usr/bin/env python3
"""The images of the product UI in data/ui.

  python3 tools/ui/make_images.py data/ui --theatre ~/.cache/viper/out/nevada
  python3 tools/ui/make_images.py data/ui              only the shapes

desk.png    paper with the contour lines of southern Nevada, behind the main menu
slab.png    the same in ink with its lower edge cut at an angle, below the ribbons
shapes.png  ribbon tips, diamonds and icons, white: a style colours them with `image-color`
shapes.rcss where they are in it

Needs numpy and Pillow, and for the first two a baked theatre (tools/terrain).
"""
from __future__ import annotations

import argparse
import math
import sys
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "terrain"))
from viper_terrain.pack import Pack  # noqa: E402
from viper_terrain.tilefile import QUANTUM, decode  # noqa: E402
from viper_terrain.tiling import CELLS, TileKey, span_deg  # noqa: E402

PAPER = (232, 227, 215)
INK = (43, 46, 131)
INK_DEEP = (27, 29, 87)
NIGHT_LINE = (143, 155, 255)

# --- contour lines ----------------------------------------------------------------------------------------------

SCALE = 4 / 3  # pixels per dp: sharp in windows of up to 2560 x 1440
DESK = (1920, 1080)  # dp
SLAB = (372, 880)
SLAB_CUT = 508  # where the cut begins on the right side
DEGREES_ACROSS = 2.9  # of longitude, on the desk
LEVEL = 10  # of the theatre's heights: posts 80 m apart
STEP_M = 40.0  # between lines; every fifth is strong


def mercator(lat):
    return np.degrees(np.log(np.tan(np.radians(45.0 + np.asarray(lat) / 2.0))))


class Heights:
    """The theatre's height tiles at LEVEL."""

    def __init__(self, theatre: Path):
        self.folder = theatre / "height"
        packed = self.folder / f"{LEVEL}.vpk"
        self.pack = Pack(packed) if packed.exists() else None

    def tile(self, x: int, y: int) -> np.ndarray:
        """Metres at its posts, from the north-west."""
        file = self.folder / TileKey(LEVEL, x, y).rel_path("vht")
        data = self.pack.read(x, y) if self.pack else file.read_bytes() if file.exists() else None
        if data is None:
            raise SystemExit(f"the theatre has no heights at level {LEVEL}, {x}, {y}")
        return decode(data).q / QUANTUM


def heights(theatre: Heights, width: int, height: int, west: float, north: float) -> np.ndarray:
    """Metres on a Mercator grid with the desk's scale."""
    step = DEGREES_ACROSS / (DESK[0] * SCALE)
    lon = west + (np.arange(width) + 0.5) * step
    y = mercator(north) - (np.arange(height) + 0.5) * step
    lat = np.degrees(2.0 * np.arctan(np.exp(np.radians(y)))) - 90.0
    span = span_deg(LEVEL)
    u, v = (lon + 180.0) / span, (90.0 - lat) / span
    out = np.zeros((height, width))
    for ty in np.unique(v.astype(int)):
        for tx in np.unique(u.astype(int)):
            rows, cols = np.nonzero(v.astype(int) == ty)[0], np.nonzero(u.astype(int) == tx)[0]
            posts = np.ix_(((v[rows] - ty) * CELLS).round().astype(int), ((u[cols] - tx) * CELLS).round().astype(int))
            out[np.ix_(rows, cols)] = theatre.tile(int(tx), int(ty))[posts]
    return out


def blur(a: np.ndarray, sigma: float) -> np.ndarray:
    margin = int(3 * sigma)
    a = np.pad(a, margin, mode="edge")
    fy, fx = np.fft.fftfreq(a.shape[0])[:, None], np.fft.rfftfreq(a.shape[1])[None]
    a = np.fft.irfft2(np.fft.rfft2(a) * np.exp(-2.0 * (math.pi * sigma) ** 2 * (fx * fx + fy * fy)), a.shape)
    return a[margin:-margin, margin:-margin]


def contour_lines(z: np.ndarray, step: float, width: float) -> np.ndarray:
    """1 on a line, 0 beside it, with smooth edges, and fainter where lines crowd."""
    gy, gx = np.gradient(z / step)
    steep = np.maximum(np.hypot(gx, gy), 1e-4)
    away = np.abs((z / step + 0.5) % 1.0 - 0.5) / steep
    return np.clip(width / 2.0 + 0.5 - away, 0.0, 1.0) * np.clip(0.33 / (steep * width), 0.0, 1.0)


def drawn(ground, ink, z: np.ndarray, faint: float, strong: float) -> np.ndarray:
    picture = np.ones((*z.shape, 3)) * np.array(ground, float)
    for step, width, alpha in ((STEP_M, 1.0, faint), (5 * STEP_M, 1.6, strong)):
        line = alpha * contour_lines(z, step, width * SCALE)
        picture += (np.array(ink, float) - picture) * line[..., None]
    return picture


def eight_bits(a: np.ndarray) -> np.ndarray:
    return np.clip(np.round(a), 0, 255).astype(np.uint8)


def make_desk(theatre: Heights, out: Path) -> None:
    width, height = (round(v * SCALE) for v in DESK)
    z = blur(heights(theatre, width, height, -117.45, 37.62), 15 * SCALE)
    picture = Image.fromarray(eight_bits(drawn(PAPER, INK, z, 0.10, 0.19)))
    # Few colours: a third of the size.
    picture.quantize(40, Image.Quantize.MEDIANCUT, dither=Image.Dither.NONE).save(out / "desk.png", optimize=True)


def make_slab(theatre: Heights, out: Path) -> None:
    width, height = (round(v * SCALE) for v in SLAB)
    z = blur(heights(theatre, width, height, -116.2, 37.75), 13 * SCALE)
    picture = drawn(INK_DEEP, NIGHT_LINE, z, 0.17, 0.32)
    x, y = np.meshgrid(np.arange(width) + 0.5, np.arange(height) + 0.5)
    fall = (SLAB[1] - SLAB_CUT) / SLAB[0]
    below = y - (SLAB[1] * SCALE - fall * x)
    opacity = np.clip(0.5 - below / math.hypot(1.0, fall), 0.0, 1.0) * 255.0
    Image.fromarray(eight_bits(np.dstack([picture, opacity]))).save(out / "slab.png", optimize=True)


# --- shapes -----------------------------------------------------------------------------------------------------

SHEET_SCALE = 2  # pixels per dp
FINER = 8  # drawn so much finer, then averaged
GAP = 2  # dp between shapes
SHEET_WIDTH = 320  # dp


def turned_square(side: float, degrees: float, middle: float):
    a = math.radians(degrees)
    corners = [(-1, -1), (1, -1), (1, 1), (-1, 1)]
    return [(middle + side / 2 * (x * math.cos(a) - y * math.sin(a)),
             middle + side / 2 * (x * math.sin(a) + y * math.cos(a))) for x, y in corners]


def line(*points):
    return ("line", points)


def loop(*points):
    return ("loop", points)


def area(*points):
    return ("area", points)


def ring(middle: float, radius: float):
    turns = [math.tau * i / 40 for i in range(40)]
    return loop(*((middle + radius * math.sin(t), middle - radius * math.cos(t)) for t in turns))


def box(x, y, width, height):
    return area((x, y), (x + width, y), (x + width, y + height), (x, y + height))


# Name: width and height in dp, the width of lines, what to draw.
SHAPES = {
    "cut": (34, 104, 0, [area((34, 0), (34, 104), (0, 104), (0, 34))]),
    "tip": (26, 62, 0, [area((0, 0), (26, 31), (0, 62))]),
    "solid": (8, 8, 0, [box(0, 0, 8, 8)]),
    "tile": (56, 56, 0, [area(*turned_square(46, -8, 28))]),
    "diamond": (40, 40, 0, [area(*turned_square(28, 45, 20))]),
    "diamond-edge": (56, 56, 1.6, [loop(*turned_square(37, 45, 28))]),
    "pointer": (30, 30, 0, [area((15, 1), (26, 28), (15, 21), (4, 28))]),
    "star": (50, 50, 2.6, [loop((25, 2), (31, 19), (48, 25), (31, 31), (25, 48), (19, 31), (2, 25), (19, 19)),
                           line((2, 25), (48, 25))]),
    # Steerpoints, as on the map.
    "stpt-turn": (18, 18, 1.8, [ring(9, 5)]),
    "stpt-initial": (18, 18, 1.8, [loop((4, 4), (14, 4), (14, 14), (4, 14))]),
    "stpt-target": (18, 18, 1.8, [loop((9, 2.5), (15.5, 14), (2.5, 14))]),
}
ICONS = {
    "missions": [line((9, 7), (25, 7)), line((9, 14), (25, 14)), line((9, 21), (25, 21)),
                 box(3, 5, 3.5, 3.5), box(3, 12, 3.5, 3.5), box(3, 19, 3.5, 3.5)],
    "map": [loop((3, 6), (10, 3), (18, 6), (25, 3), (25, 22), (18, 25), (10, 22), (3, 25)),
            line((10, 3), (10, 22)), line((18, 6), (18, 25))],
    "controls": [line((14, 17), (14, 7)), loop((5, 24), (23, 24), (20, 17), (8, 17)), box(11, 3, 6, 5)],
    "exit": [line((14, 3), (14, 13)),
             line((8, 7), (5, 11), (5, 19), (9, 24), (19, 24), (23, 19), (23, 11), (20, 7))],
    "runway": [loop((10, 25), (12, 3), (16, 3), (18, 25)),
               line((14, 6), (14, 9)), line((14, 12), (14, 16)), line((14, 19), (14, 23))],
    "air": [line((3, 22), (25, 22)), line((5, 17), (14, 5), (23, 17)), line((14, 5), (14, 17))],
    "intercept": [line((14, 2), (14, 9)), line((14, 19), (14, 26)), line((2, 14), (9, 14)), line((19, 14), (26, 14)),
                  loop((8, 8), (20, 8), (20, 20), (8, 20)), box(12.5, 12.5, 3, 3)],
    "resume": [area((8, 5), (22, 14), (8, 23))],
    "again": [line((22, 8), (22, 14), (16, 14)),
              line((21, 13), (17, 7), (10, 6), (5, 11), (5, 17), (10, 22), (17, 22), (21, 19))],
    "end": [line((7, 7), (21, 21)), line((21, 7), (7, 21))],
    "back": [line((23, 14), (6, 14)), line((13, 7), (6, 14), (13, 21))],
}
SHAPES |= {f"icon-{name}": (28, 28, 2, parts) for name, parts in ICONS.items()}


def draw(width: float, height: float, line_width: float, parts) -> Image.Image:
    fine = SHEET_SCALE * FINER
    image = Image.new("L", (width * fine, height * fine))
    pen = ImageDraw.Draw(image)
    for kind, points in parts:
        points = [(x * fine, y * fine) for x, y in points]
        if kind == "area":
            pen.polygon(points, fill=255)
            continue
        path = [*points, points[0], points[1]] if kind == "loop" else points
        pen.line(path, fill=255, width=round(line_width * fine), joint="curve")
        if kind == "line":  # square ends
            half = line_width * fine / 2
            for x, y in (points[0], points[-1]):
                pen.rectangle((x - half, y - half, x + half, y + half), fill=255)
    return image.resize((width * SHEET_SCALE, height * SHEET_SCALE), Image.Resampling.BOX)


def make_shapes(out: Path) -> None:
    places = {}
    x = y = row_height = 0
    for name, (width, height, _, _) in sorted(SHAPES.items(), key=lambda shape: -shape[1][1]):
        if x + width > SHEET_WIDTH:
            x, y, row_height = 0, y + row_height + GAP, 0
        places[name] = (x, y, width, height)
        x, row_height = x + width + GAP, max(row_height, height)
    opacity = Image.new("L", (SHEET_WIDTH * SHEET_SCALE, (y + row_height) * SHEET_SCALE))
    for name, (left, top, _, _) in places.items():
        opacity.paste(draw(*SHAPES[name]), (left * SHEET_SCALE, top * SHEET_SCALE))
    white = Image.new("L", opacity.size, 255)
    Image.merge("RGBA", (white, white, white, opacity)).save(out / "shapes.png", optimize=True)

    # Stretched as it is, so only its middle: its edges would fade into what is beside it.
    left, top, width, height = places["solid"]
    places["solid"] = (left + 2, top + 2, width - 4, height - 4)
    rules = "\n".join(f"    {name}: " + " ".join(f"{v * SHEET_SCALE}px" for v in place) + ";"
                      for name, place in places.items())
    (out / "shapes.rcss").write_text(
        "/* Written by tools/ui/make_images.py, with shapes.png. */\n"
        f"@spritesheet shapes {{\n    src: shapes.png;\n    resolution: {SHEET_SCALE}x;\n\n{rules}\n}}\n",
        encoding="utf-8")


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("out", type=Path)
    parser.add_argument("--theatre", type=Path)
    options = parser.parse_args()
    make_shapes(options.out)
    if options.theatre:
        theatre = Heights(options.theatre)
        make_desk(theatre, options.out)
        make_slab(theatre, options.out)
    for name in ("desk.png", "slab.png", "shapes.png"):
        if (options.out / name).exists():
            print(name, Image.open(options.out / name).size, (options.out / name).stat().st_size // 1024, "kB")
    return 0


if __name__ == "__main__":
    sys.exit(main())
