"""The extractor's projection: metres east and north of an anchor, linear in
degrees with the WGS-84 metres per degree at the anchor's latitude. The scene
file's header carries the two constants, so the loader inverts it exactly.
Stdlib only."""
from __future__ import annotations

import math
from dataclasses import dataclass

SEMI_MAJOR = 6378137.0
FLATTENING = 1.0 / 298.257223563
E2 = FLATTENING * (2.0 - FLATTENING)


@dataclass(frozen=True)
class Projection:
    lat0: float
    lon0: float
    m_per_deg_lat: float
    m_per_deg_lon: float

    @classmethod
    def at(cls, lat0: float, lon0: float) -> "Projection":
        phi = math.radians(lat0)
        w = math.sqrt(1.0 - E2 * math.sin(phi) ** 2)
        return cls(lat0, lon0, math.radians(1.0) * SEMI_MAJOR * (1.0 - E2) / w ** 3,
                   math.radians(1.0) * SEMI_MAJOR * math.cos(phi) / w)

    def to_local(self, lat: float, lon: float) -> tuple[float, float]:
        return (lon - self.lon0) * self.m_per_deg_lon, (lat - self.lat0) * self.m_per_deg_lat

    def to_geodetic(self, east: float, north: float) -> tuple[float, float]:
        return self.lat0 + north / self.m_per_deg_lat, self.lon0 + east / self.m_per_deg_lon
