"""Gridded terrain: elevation per cell, ``OBSTACLE`` (-1) marks blocked cells."""

from __future__ import annotations

import numpy as np

OBSTACLE = -1.0


class TerrainMap:
    """Elevation grid indexed ``terrain[x, y]`` (cell size = 1 m)."""

    def __init__(
        self,
        width: int = 300,
        length: int = 300,
        slope_percentage: float = 0.0,
        seed: int | None = None,
        terrain: np.ndarray | None = None,
    ) -> None:
        self.rng = np.random.default_rng(seed)
        self.slope_percentage = slope_percentage
        if terrain is not None:
            self.terrain = np.asarray(terrain, dtype=np.float64)
            self.width, self.length = self.terrain.shape
        else:
            self.width, self.length = width, length
            self.terrain = self._create_map()
        self.start_point: tuple[int, int] | None = None
        self.end_point: tuple[int, int] | None = None

    @classmethod
    def load(cls, filename: str) -> TerrainMap:
        return cls(terrain=np.load(filename))

    def _create_map(self) -> np.ndarray:
        x = np.arange(self.width, dtype=np.float64) * (self.slope_percentage / 100.0)
        return np.repeat(x[:, None], self.length, axis=1)

    @property
    def shape(self) -> tuple[int, int]:
        return self.terrain.shape  # type: ignore[return-value]

    @property
    def obstacle_mask(self) -> np.ndarray:
        return self.terrain == OBSTACLE

    def in_bounds(self, x: int, y: int) -> bool:
        return 0 <= x < self.width and 0 <= y < self.length

    def add_random_obstacles(self, num_obstacles: int) -> None:
        xs = self.rng.integers(0, self.width, num_obstacles)
        ys = self.rng.integers(0, self.length, num_obstacles)
        self.terrain[xs, ys] = OBSTACLE

    def set_points(self, start: tuple[int, int], end: tuple[int, int]) -> None:
        self.start_point = start
        self.end_point = end

    def elevation_at(self, x: float, y: float) -> float:
        """Nearest-cell elevation, position clamped to the map."""
        xi = min(max(int(x), 0), self.width - 1)
        yi = min(max(int(y), 0), self.length - 1)
        return float(self.terrain[xi, yi])

    def save_map(self, filename: str) -> None:
        np.save(filename, self.terrain)
