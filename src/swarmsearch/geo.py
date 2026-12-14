"""
Converting between GPS coordinates and a local flat frame.

All the search maths (grid, sensor, planners) works in metres on a flat
"east / north" plane centred on a mission origin. Search areas are at most
a few kilometres across, so treating the Earth as flat there is accurate
to well under a metre.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

from .geometry import EARTH_RADIUS_M, geo_to_local


@dataclass(frozen=True)
class LocalFrame:
    """A flat east/north frame (metres) anchored at origin_lat/origin_lon."""

    origin_lat: float
    origin_lon: float

    def to_local(self, lat: float, lon: float) -> tuple[float, float]:
        """GPS -> (east_m, north_m). Reuses the v0.1 helper."""
        return geo_to_local(lat, lon, self.origin_lat, self.origin_lon)

    def to_geo(self, east_m: float, north_m: float) -> tuple[float, float]:
        """(east_m, north_m) -> GPS. Inverse of to_local."""
        lat = self.origin_lat + math.degrees(north_m / EARTH_RADIUS_M)
        mean_lat = math.radians((lat + self.origin_lat) / 2.0)
        lon = self.origin_lon + math.degrees(
            east_m / (EARTH_RADIUS_M * math.cos(mean_lat))
        )
        return lat, lon


def frame_for_polygon(polygon_latlon: list[tuple[float, float]]) -> LocalFrame:
    """Use the south-west corner of the polygon's bounding box as origin,
    so every local coordinate inside the area is positive."""
    lats = [p[0] for p in polygon_latlon]
    lons = [p[1] for p in polygon_latlon]
    return LocalFrame(min(lats), min(lons))
