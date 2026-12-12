"""Planner interface shared by all path planners."""

from __future__ import annotations

import math
from collections.abc import Sequence
from typing import Protocol, runtime_checkable

import numpy as np

Point = tuple[float, float]
Path = list[Point]


@runtime_checkable
class Planner(Protocol):
    """Anything that turns (terrain, start, goal) into a path, or ``None``."""

    def plan(self, terrain: np.ndarray, start: Point, goal: Point) -> Path | None: ...


def path_length(path: Sequence[Point]) -> float:
    return sum(math.dist(a, b) for a, b in zip(path, path[1:], strict=False))
