"""Grid planners: A* and Dijkstra (A* with a zero heuristic).

Moves are 8-connected (or 4-connected), never cut corners past an obstacle, and are rejected
when the elevation step between cells exceeds ``max_elevation_diff``.
"""

from __future__ import annotations

import heapq
import math

import numpy as np

from mine_sim.terrain import OBSTACLE

from .base import Path, Point

_SQRT2 = math.sqrt(2.0)
_MOVES_4 = ((-1, 0), (1, 0), (0, -1), (0, 1))
_MOVES_8 = (*_MOVES_4, (-1, -1), (-1, 1), (1, -1), (1, 1))


def _octile(dx: int, dy: int) -> float:
    dx, dy = abs(dx), abs(dy)
    return (dx + dy) + (_SQRT2 - 2.0) * min(dx, dy)


class GridPlanner:
    """Best-first search over the terrain grid. ``heuristic_weight=0`` gives Dijkstra."""

    def __init__(
        self,
        max_elevation_diff: float = 5.0,
        eight_way: bool = True,
        heuristic_weight: float = 1.0,
    ) -> None:
        self.max_elevation_diff = max_elevation_diff
        self.moves = _MOVES_8 if eight_way else _MOVES_4
        self.heuristic_weight = heuristic_weight

    def plan(self, terrain: np.ndarray, start: Point, goal: Point) -> Path | None:
        w, h = terrain.shape
        s = (int(start[0]), int(start[1]))
        g = (int(goal[0]), int(goal[1]))
        for p in (s, g):
            if not (0 <= p[0] < w and 0 <= p[1] < h) or terrain[p] == OBSTACLE:
                return None

        blocked = (terrain == OBSTACLE).tolist()  # list-of-lists: much faster than ndarray indexing
        elev = terrain.tolist()
        max_dz = self.max_elevation_diff
        wt = self.heuristic_weight
        moves = [(dx, dy, math.hypot(dx, dy)) for dx, dy in self.moves]

        best = {s: 0.0}
        parent: dict[tuple[int, int], tuple[int, int]] = {}
        closed: set[tuple[int, int]] = set()
        heap = [(wt * _octile(g[0] - s[0], g[1] - s[1]), 0.0, s)]

        while heap:
            _, cost, cur = heapq.heappop(heap)
            if cur in closed:
                continue
            if cur == g:
                path = [cur]
                while cur in parent:
                    cur = parent[cur]
                    path.append(cur)
                return [(float(x), float(y)) for x, y in reversed(path)]
            closed.add(cur)
            cx, cy = cur
            for dx, dy, step in moves:
                nx, ny = cx + dx, cy + dy
                if not (0 <= nx < w and 0 <= ny < h) or blocked[nx][ny]:
                    continue
                if abs(elev[nx][ny] - elev[cx][cy]) > max_dz:
                    continue
                if dx and dy and (blocked[cx + dx][cy] or blocked[cx][cy + dy]):
                    continue  # no corner cutting
                nxt = (nx, ny)
                new_cost = cost + step
                if new_cost < best.get(nxt, math.inf):
                    best[nxt] = new_cost
                    parent[nxt] = cur
                    f = new_cost + wt * _octile(g[0] - nx, g[1] - ny)
                    heapq.heappush(heap, (f, new_cost, nxt))
        return None


class AStar(GridPlanner):
    """A* with octile heuristic."""


class Dijkstra(GridPlanner):
    """Uniform-cost search (no heuristic)."""

    def __init__(self, max_elevation_diff: float = 5.0, eight_way: bool = True) -> None:
        super().__init__(max_elevation_diff, eight_way, heuristic_weight=0.0)
