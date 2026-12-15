"""Runways flattened into the DEM from published threshold data (DR-12).

Each runway is a straight strip between its two thresholds. Along the strip
the surface height runs linearly between the two published threshold
elevations; across it the surface is level. The DEM is replaced by that
surface over the paved width plus a shoulder, and blended back to the DEM
over a further distance with a smoothstep. Cells whose centre lies on the
paved area get the RUNWAY material.

Distances use a local tangent plane at the runway midpoint with the WGS-84
meridian and prime-vertical radii, which is accurate to centimetres over a
few kilometres.
"""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np

A = 6378137.0
E2 = (1.0 / 298.257223563) * (2.0 - 1.0 / 298.257223563)
FT = 0.3048


def dms(text: str) -> float:
    """'36-13.601667N' or '115-02.808167W' (degrees-decimal minutes) to degrees."""
    hemi = text[-1].upper()
    deg, minutes = text[:-1].split("-", 1)
    v = int(deg) + float(minutes) / 60.0
    return -v if hemi in "SW" else v


@dataclass
class Runway:
    airport: str
    ident: str
    lat: tuple[float, float]       # thresholds (end 1, end 2), degrees
    lon: tuple[float, float]
    elev_ft: tuple[float, float]   # NAVD88 threshold elevations
    width_ft: float
    shoulder_m: float = 15.0
    overrun_m: float = 60.0
    blend_m: float = 120.0

    def frame(self):
        lat_m = 0.5 * (self.lat[0] + self.lat[1])
        lon_m = 0.5 * (self.lon[0] + self.lon[1])
        s = np.sin(np.radians(lat_m))
        w = np.sqrt(1.0 - E2 * s * s)
        m_lat = np.radians(1.0) * A * (1.0 - E2) / (w ** 3)
        m_lon = np.radians(1.0) * A / w * np.cos(np.radians(lat_m))
        return lat_m, lon_m, m_lat, m_lon

    def local(self, lat: np.ndarray, lon: np.ndarray):
        """(along, across) metres from threshold 1; along points to threshold 2."""
        lat_m, lon_m, m_lat, m_lon = self.frame()
        e = (np.asarray(lon) - lon_m) * m_lon
        n = (np.asarray(lat) - lat_m) * m_lat
        e1, n1 = (self.lon[0] - lon_m) * m_lon, (self.lat[0] - lat_m) * m_lat
        e2, n2 = (self.lon[1] - lon_m) * m_lon, (self.lat[1] - lat_m) * m_lat
        length = float(np.hypot(e2 - e1, n2 - n1))
        ue, un = (e2 - e1) / length, (n2 - n1) / length
        along = (e - e1) * ue + (n - n1) * un
        across = -(e - e1) * un + (n - n1) * ue
        return along, across, length

    def surface(self, lat, lon, geoid) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        """Ellipsoid height of the runway surface, blend weight (1 on the
        flattened strip, 0 outside the blend zone), and paved mask."""
        along, across, length = self.local(lat, lon)
        n = geoid.undulation(np.array(self.lat), np.array(self.lon))
        h1 = self.elev_ft[0] * FT + n[0]
        h2 = self.elev_ft[1] * FT + n[1]
        t = np.clip(along / length, 0.0, 1.0)
        h = h1 + t * (h2 - h1)
        half = 0.5 * self.width_ft * FT
        # Distance outside the flattened rectangle (0 inside it).
        da = np.maximum(np.maximum(-self.overrun_m - along, along - (length + self.overrun_m)), 0.0)
        dc = np.maximum(np.abs(across) - (half + self.shoulder_m), 0.0)
        d = np.hypot(da, dc)
        x = np.clip(1.0 - d / self.blend_m, 0.0, 1.0)
        w = x * x * (3.0 - 2.0 * x)
        paved = (np.abs(across) <= half) & (along >= 0.0) & (along <= length)
        return h, w, paved


def apply(runways: list[Runway], lat, lon, h_ell: np.ndarray, geoid) -> np.ndarray:
    out = h_ell.copy()
    for rw in runways:
        hs, w, _ = rw.surface(lat, lon, geoid)
        out = w * hs + (1.0 - w) * out
    return out


def paved(runways: list[Runway], lat, lon) -> np.ndarray:
    m = np.zeros(np.shape(lat), dtype=bool)
    for rw in runways:
        along, across, length = rw.local(lat, lon)
        m |= (np.abs(across) <= 0.5 * rw.width_ft * FT) & (along >= 0.0) & (along <= length)
    return m


def bbox(runways: list[Runway], margin_deg: float = 0.01):
    lats = [v for r in runways for v in r.lat]
    lons = [v for r in runways for v in r.lon]
    return min(lats) - margin_deg, max(lats) + margin_deg, min(lons) - margin_deg, max(lons) + margin_deg
