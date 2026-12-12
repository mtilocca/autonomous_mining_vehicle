"""GPS / RTK sensor simulation with quality-dependent error models (local metric frame)."""

from __future__ import annotations

import math
from dataclasses import dataclass
from enum import Enum

import numpy as np

from mine_sim.terrain import OBSTACLE, TerrainMap


class GPSQuality(Enum):
    NO_FIX = 0
    STANDARD_GPS = 1
    DGPS = 2
    RTK_FIXED = 4
    RTK_FLOAT = 5


@dataclass
class GPSReading:
    """One fix in the local terrain frame (x, y in cells/metres, elevation in metres)."""

    x: float
    y: float
    elevation: float
    accuracy_horizontal: float
    accuracy_vertical: float
    quality: GPSQuality
    num_satellites: int
    timestamp: float
    true_position: tuple[float, float, float] | None = None


_ERROR_PARAMS = {
    GPSQuality.STANDARD_GPS: dict(h_std=3.0, v_std=5.0, acc95=5.0),
    GPSQuality.DGPS: dict(h_std=1.0, v_std=2.0, acc95=2.0),
    GPSQuality.RTK_FLOAT: dict(h_std=0.3, v_std=0.5, acc95=0.6),
    GPSQuality.RTK_FIXED: dict(h_std=0.02, v_std=0.05, acc95=0.05),
}


class GPSRTKSimulator:
    """Simulated GNSS receiver. Deterministic given ``seed``; timestamps are caller-supplied."""

    def __init__(
        self,
        terrain_map: TerrainMap,
        base_station_pos: tuple[float, float] | None = None,
        seed: int | None = None,
        multipath_probability: float = 0.1,
        atmospheric_error_scale: float = 1.0,
    ) -> None:
        self.terrain_map = terrain_map
        self.base_station_pos = base_station_pos or (terrain_map.width // 2, terrain_map.length // 2)
        self.rng = np.random.default_rng(seed)
        self.multipath_probability = multipath_probability
        self.atmospheric_error_scale = atmospheric_error_scale

    def _distance_to_base(self, x: float, y: float) -> float:
        return math.hypot(x - self.base_station_pos[0], y - self.base_station_pos[1])

    def _satellite_count(self, x: float, y: float) -> int:
        n = 12
        if self.terrain_map.elevation_at(x, y) == OBSTACLE:
            n -= 4
        n += int(self.rng.integers(-3, 3))  # -3..+2
        return max(4, min(16, n))

    def _quality(self, x: float, y: float, sats: int) -> GPSQuality:
        d = self._distance_to_base(x, y)
        if sats < 4:
            return GPSQuality.NO_FIX
        if d < 10_000 and sats >= 8:
            return GPSQuality.RTK_FIXED if self.rng.random() > 0.1 else GPSQuality.RTK_FLOAT
        if d < 20_000 and sats >= 6:
            return GPSQuality.RTK_FLOAT
        return GPSQuality.DGPS if sats >= 6 else GPSQuality.STANDARD_GPS

    def _add_errors(
        self, pos: tuple[float, float, float], q: GPSQuality
    ) -> tuple[float, float, float]:
        if q is GPSQuality.NO_FIX:
            return pos
        p = _ERROR_PARAMS[q]
        h = self.rng.normal(0, p["h_std"]) * self.atmospheric_error_scale
        v = self.rng.normal(0, p["v_std"]) * self.atmospheric_error_scale
        if self.rng.random() < self.multipath_probability:
            h += self.rng.normal(0, p["h_std"] * 2)
        ang = self.rng.uniform(0, 2 * math.pi)
        return (pos[0] + h * math.cos(ang), pos[1] + h * math.sin(ang), pos[2] + v)

    def get_gps_reading(
        self, true_position: tuple[float, float, float], timestamp: float = 0.0
    ) -> GPSReading:
        x = min(max(true_position[0], 0), self.terrain_map.width - 1)
        y = min(max(true_position[1], 0), self.terrain_map.length - 1)
        truth = (x, y, self.terrain_map.elevation_at(x, y))
        sats = self._satellite_count(x, y)
        q = self._quality(x, y, sats)
        mx, my, mz = self._add_errors(truth, q)
        acc = _ERROR_PARAMS.get(q, _ERROR_PARAMS[GPSQuality.STANDARD_GPS])["acc95"]
        return GPSReading(mx, my, mz, acc, acc * 1.5, q, sats, timestamp, truth)

    def simulate_trajectory(
        self, waypoints: list[tuple[float, float]], samples_per_segment: int = 10
    ) -> list[GPSReading]:
        readings = []
        for a, b in zip(waypoints, waypoints[1:], strict=False):
            for j in range(samples_per_segment):
                t = j / samples_per_segment
                x, y = a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])
                readings.append(self.get_gps_reading((x, y, 0.0), timestamp=float(len(readings))))
        return readings

    @staticmethod
    def position_error(reading: GPSReading) -> float:
        if reading.true_position is None:
            return 0.0
        return math.hypot(reading.x - reading.true_position[0], reading.y - reading.true_position[1])

    def get_performance_stats(self, readings: list[GPSReading]) -> dict:
        if not readings:
            return {}
        errors = np.array([self.position_error(r) for r in readings])
        counts: dict[str, int] = {}
        for r in readings:
            counts[r.quality.name] = counts.get(r.quality.name, 0) + 1
        return {
            "mean_error": float(errors.mean()),
            "rms_error": float(np.sqrt((errors**2).mean())),
            "max_error": float(errors.max()),
            "percentile_95": float(np.percentile(errors, 95)),
            "quality_distribution": counts,
            "total_readings": len(readings),
        }
