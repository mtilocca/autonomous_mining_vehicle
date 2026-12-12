"""Local ENU (x=east, y=north, metres) <-> WGS-84 lat/lon, equirectangular (fine for <~20 km)."""

from __future__ import annotations

import math

EARTH_RADIUS_M = 6_378_137.0


def local_to_geodetic(x: float, y: float, lat0: float, lon0: float) -> tuple[float, float]:
    lat = lat0 + math.degrees(y / EARTH_RADIUS_M)
    lon = lon0 + math.degrees(x / (EARTH_RADIUS_M * math.cos(math.radians(lat0))))
    return lat, lon


def geodetic_to_local(lat: float, lon: float, lat0: float, lon0: float) -> tuple[float, float]:
    y = math.radians(lat - lat0) * EARTH_RADIUS_M
    x = math.radians(lon - lon0) * EARTH_RADIUS_M * math.cos(math.radians(lat0))
    return x, y
