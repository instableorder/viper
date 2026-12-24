"""Tree scatter for the stress scene: seeded, deterministic, exclusions from
OpenStreetMap geometry, density from the theatre's surface classes.

Same seed and same inputs give the same trees, byte for byte: the generator
is PCG32 (the same algorithm as viper::core::Pcg32, implemented here so
nothing depends on Python's `random`), the cells are visited in row-major
order, and a cell's random numbers are always drawn whether or not the tree
is then excluded, so changing the exclusions moves only the trees they
touch. Stdlib only. Distances use math.hypot, whose rounding changed between
CPython versions, so a tree sitting exactly on a keep-out boundary can shift
across Python versions; within one version the output is identical.
"""
from __future__ import annotations

import math
from typing import Callable, Iterable, Sequence

_MASK64 = (1 << 64) - 1
_MULT = 6364136223846793005

# The classes of engine/terrain/include/viper/terrain/material.hpp.
CLASSES = {"unknown": 0, "water": 1, "runway": 2, "paved": 3, "built": 4, "bare": 5, "shrub": 6,
           "grass": 7, "crop": 8, "trees": 9, "wetland": 10, "snow": 11}

# Trees per hectare by surface class, before the global cap: forest, scrub and
# the yards and street trees of a built-up area. Water, paved ground, runways
# and snow get none.
DENSITY_PER_HA = {0: 0.0, 1: 0.0, 2: 0.0, 3: 0.0, 4: 12.0, 5: 0.5, 6: 25.0, 7: 6.0, 8: 6.0, 9: 250.0,
                  10: 40.0, 11: 0.0}


class Pcg32:
    """PCG-XSH-RR 64/32 with the seed and stream of viper::core::Pcg32."""

    def __init__(self, seed: int, stream: int):
        self.state = 0
        self.inc = ((stream << 1) | 1) & _MASK64
        self.next()
        self.state = (self.state + seed) & _MASK64
        self.next()

    def next(self) -> int:
        old = self.state
        self.state = (old * _MULT + self.inc) & _MASK64
        xorshifted = (((old >> 18) ^ old) >> 27) & 0xFFFFFFFF
        rot = old >> 59
        return ((xorshifted >> rot) | (xorshifted << ((-rot) & 31))) & 0xFFFFFFFF

    def unit(self) -> float:
        """Uniform in [0, 1), 32 bits."""
        return self.next() / 4294967296.0


class Exclusions:
    """Where no tree may stand: corridors along lines and filled polygons, with a
    margin each, found through a uniform grid of buckets."""

    BUCKET_M = 64.0

    def __init__(self) -> None:
        self._buckets: dict[tuple[int, int], list[tuple]] = {}
        self.shapes = 0

    def _add(self, shape: tuple, x0: float, y0: float, x1: float, y1: float) -> None:
        b = self.BUCKET_M
        for ix in range(math.floor(x0 / b), math.floor(x1 / b) + 1):
            for iy in range(math.floor(y0 / b), math.floor(y1 / b) + 1):
                self._buckets.setdefault((ix, iy), []).append(shape)
        self.shapes += 1

    def add_line(self, points: Sequence[tuple[float, float]], half_width: float) -> None:
        """A corridor of `half_width` metres either side of a polyline."""
        for (ax, ay), (bx, by) in zip(points, points[1:]):
            # Cut long segments so a diagonal's bounding box stays a few buckets.
            n = max(1, math.ceil(math.hypot(bx - ax, by - ay) / self.BUCKET_M))
            for i in range(n):
                px, py = ax + (bx - ax) * i / n, ay + (by - ay) * i / n
                qx, qy = ax + (bx - ax) * (i + 1) / n, ay + (by - ay) * (i + 1) / n
                self._add(("seg", px, py, qx, qy, half_width), min(px, qx) - half_width,
                          min(py, qy) - half_width, max(px, qx) + half_width, max(py, qy) + half_width)

    def add_polygon(self, ring: Sequence[tuple[float, float]], margin: float) -> None:
        """The inside of a ring (open) and a band of `margin` metres around it."""
        if len(ring) < 3:
            return
        xs = [p[0] for p in ring]
        ys = [p[1] for p in ring]
        self._add(("poly", tuple(ring), margin), min(xs) - margin, min(ys) - margin, max(xs) + margin,
                  max(ys) + margin)

    def excluded(self, x: float, y: float) -> bool:
        b = self.BUCKET_M
        for shape in self._buckets.get((math.floor(x / b), math.floor(y / b)), ()):
            if shape[0] == "seg":
                _, ax, ay, bx, by, hw = shape
                if _dist_to_segment(x, y, ax, ay, bx, by) <= hw:
                    return True
            else:
                _, ring, margin = shape
                if _inside(x, y, ring) or (margin > 0.0 and _dist_to_ring(x, y, ring) <= margin):
                    return True
        return False


def _dist_to_segment(px: float, py: float, ax: float, ay: float, bx: float, by: float) -> float:
    dx, dy = bx - ax, by - ay
    len2 = dx * dx + dy * dy
    t = 0.0 if len2 == 0.0 else max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / len2))
    return math.hypot(px - (ax + t * dx), py - (ay + t * dy))


def _dist_to_ring(x: float, y: float, ring: Sequence[tuple[float, float]]) -> float:
    return min(_dist_to_segment(x, y, *ring[i], *ring[(i + 1) % len(ring)]) for i in range(len(ring)))


def _inside(x: float, y: float, ring: Sequence[tuple[float, float]]) -> bool:
    inside = False
    j = len(ring) - 1
    for i in range(len(ring)):
        xi, yi = ring[i]
        xj, yj = ring[j]
        if (yi > y) != (yj > y) and x < (xj - xi) * (y - yi) / (yj - yi) + xi:
            inside = not inside
        j = i
    return inside


def class_grid(box: tuple[float, float, float, float], cell_m: float,
               class_at: Callable[[float, float], int]) -> tuple[bytearray, int, int]:
    """The surface class at the middle of each cell of the box (east0, north0,
    east1, north1), row-major from the south-west corner."""
    e0, n0, e1, n1 = box
    nx = max(1, math.ceil((e1 - e0) / cell_m))
    ny = max(1, math.ceil((n1 - n0) / cell_m))
    grid = bytearray(nx * ny)
    for cy in range(ny):
        n = n0 + (cy + 0.5) * cell_m
        row = cy * nx
        for cx in range(nx):
            grid[row + cx] = class_at(e0 + (cx + 0.5) * cell_m, n)
    return grid, nx, ny


def scatter(box: tuple[float, float, float, float], cell_m: float, grid: bytes | bytearray, nx: int,
            ny: int, exclusions: Exclusions, seed: int, max_trees: int,
            density_per_ha: dict[int, float] | None = None) -> list[tuple[float, float, float, float]]:
    """Trees as (east, north, scale, yaw), at most about `max_trees`.

    Each cell takes int(d) trees and one more with probability frac(d), d the
    class's density times the cell's area, scaled down by one factor for the
    whole box if the box's expected total is above `max_trees` (so the forest
    thins evenly instead of stopping at the first rows).
    """
    density = density_per_ha or DENSITY_PER_HA
    per_cell = {c: d * cell_m * cell_m / 10000.0 for c, d in density.items()}
    counts = [0] * 256
    for c in grid:
        counts[c] += 1
    expected = sum(per_cell.get(c, 0.0) * counts[c] for c in range(256))
    k = 1.0 if expected <= max_trees else max_trees / expected
    e0, n0, _, _ = box
    rng = Pcg32(seed, 1)
    two_pi = 2.0 * math.pi
    trees: list[tuple[float, float, float, float]] = []
    for cy in range(ny):
        row = cy * nx
        for cx in range(nx):
            d = per_cell.get(grid[row + cx], 0.0) * k
            if d <= 0.0:
                continue
            n = int(d)
            if rng.unit() < d - n:
                n += 1
            for _ in range(n):
                x = e0 + (cx + rng.unit()) * cell_m
                y = n0 + (cy + rng.unit()) * cell_m
                scale = 0.7 + 0.6 * rng.unit()
                yaw = rng.unit() * two_pi
                if not exclusions.excluded(x, y):
                    trees.append((x, y, scale, yaw))
    return trees
