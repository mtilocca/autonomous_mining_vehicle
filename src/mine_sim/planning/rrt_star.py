"""RRT* in continuous space over the terrain grid."""

from __future__ import annotations

import math

import numpy as np

from mine_sim.terrain import OBSTACLE

from .base import Path, Point


class RRTStar:
    def __init__(
        self,
        max_elevation_diff: float = 5.0,
        expand_dis: float = 3.0,
        goal_sample_rate: float = 0.05,
        max_iter: int = 2000,
        search_until_max_iter: bool = False,
        seed: int | None = None,
    ) -> None:
        self.max_elevation_diff = max_elevation_diff
        self.expand_dis = expand_dis
        self.goal_sample_rate = goal_sample_rate
        self.max_iter = max_iter
        self.search_until_max_iter = search_until_max_iter
        self.rng = np.random.default_rng(seed)

    # -- collision ---------------------------------------------------------------------------
    def _edge_free(self, terrain: np.ndarray, a: np.ndarray, b: np.ndarray) -> bool:
        """Sample the segment a->b every ~0.5 cell; check bounds, obstacles, elevation step."""
        w, h = terrain.shape
        n = max(2, int(math.ceil(np.linalg.norm(b - a) / 0.5)) + 1)
        ts = np.linspace(0.0, 1.0, n)
        pts = a[None, :] + ts[:, None] * (b - a)[None, :]
        ix = pts[:, 0].astype(int)
        iy = pts[:, 1].astype(int)
        if (pts < 0).any() or (ix >= w).any() or (iy >= h).any():
            return False
        z = terrain[ix, iy]
        if (z == OBSTACLE).any():
            return False
        return bool((np.abs(np.diff(z)) <= self.max_elevation_diff).all())

    # -- planning ----------------------------------------------------------------------------
    def plan(self, terrain: np.ndarray, start: Point, goal: Point) -> Path | None:
        w, h = terrain.shape
        s = np.array(start, dtype=float)
        g = np.array(goal, dtype=float)
        cap = self.max_iter + 2
        pos = np.zeros((cap, 2))
        cost = np.zeros(cap)
        parent = np.full(cap, -1, dtype=int)
        children: list[set[int]] = [set() for _ in range(cap)]
        pos[0] = s
        n = 1
        radius = self.expand_dis * 2.0
        best_goal: int | None = None
        best_goal_cost = math.inf

        for _ in range(self.max_iter):
            rnd = (
                g
                if self.rng.random() < self.goal_sample_rate
                else self.rng.uniform((0, 0), (w, h))
            )
            d = np.linalg.norm(pos[:n] - rnd, axis=1)
            near = int(d.argmin())
            vec = rnd - pos[near]
            dist = float(np.linalg.norm(vec))
            if dist == 0.0:
                continue
            new = pos[near] + vec / dist * min(self.expand_dis, dist)
            if not self._edge_free(terrain, pos[near], new):
                continue

            dn = np.linalg.norm(pos[:n] - new, axis=1)
            nbrs = np.nonzero(dn <= radius)[0]
            # choose best collision-free parent
            best_p, best_c = near, cost[near] + float(np.linalg.norm(new - pos[near]))
            for j in nbrs:
                c = cost[j] + dn[j]
                if c < best_c and self._edge_free(terrain, pos[j], new):
                    best_p, best_c = int(j), c
            idx = n
            pos[idx], cost[idx], parent[idx] = new, best_c, best_p
            children[best_p].add(idx)
            n += 1

            # rewire neighbours through the new node
            for j in nbrs:
                j = int(j)
                if j == best_p:
                    continue
                c = best_c + dn[j]
                if c < cost[j] and self._edge_free(terrain, new, pos[j]):
                    children[parent[j]].discard(j)
                    parent[j] = idx
                    children[idx].add(j)
                    delta = c - cost[j]
                    stack = [j]
                    while stack:  # propagate cost reduction to the subtree
                        u = stack.pop()
                        cost[u] += delta
                        stack.extend(children[u])

            # try to connect to goal
            dg = float(np.linalg.norm(new - g))
            if dg <= self.expand_dis and self._edge_free(terrain, new, g):
                total = best_c + dg
                if total < best_goal_cost:
                    best_goal_cost, best_goal = total, idx
                if not self.search_until_max_iter:
                    break

        if best_goal is None:
            return None
        out: Path = [(float(g[0]), float(g[1]))]
        i = best_goal
        while i != -1:
            out.append((float(pos[i, 0]), float(pos[i, 1])))
            i = int(parent[i])
        out.reverse()
        return out
