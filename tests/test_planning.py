import math

import numpy as np
import pytest

from mine_sim import OBSTACLE
from mine_sim.planning import AStar, Dijkstra, Planner, RRTStar, path_length


@pytest.mark.parametrize("planner", [AStar(), Dijkstra(), RRTStar(seed=0)])
def test_satisfies_protocol(planner):
    assert isinstance(planner, Planner)


def test_astar_routes_through_gap(wall_terrain):
    path = AStar().plan(wall_terrain, (2, 2), (18, 2))
    assert path[0] == (2.0, 2.0) and path[-1] == (18.0, 2.0)
    assert all(wall_terrain[int(x), int(y)] != OBSTACLE for x, y in path)
    assert any(y >= 15 for _, y in path)  # had to detour via the gap


def test_astar_and_dijkstra_same_cost(terrain_map):
    a = AStar().plan(terrain_map.terrain, (5, 5), (50, 50))
    d = Dijkstra().plan(terrain_map.terrain, (5, 5), (50, 50))
    assert a is not None and d is not None
    assert math.isclose(path_length(a), path_length(d), rel_tol=1e-9)


def test_straight_line_is_optimal():
    path = AStar().plan(np.zeros((10, 10)), (0, 0), (9, 9))
    assert math.isclose(path_length(path), 9 * math.sqrt(2))


def test_no_corner_cutting():
    t = np.zeros((3, 3))
    t[1, 0] = t[0, 1] = OBSTACLE  # diagonal squeeze at the start
    assert AStar().plan(t, (0, 0), (2, 2)) is None


def test_unreachable_and_blocked_endpoints(wall_terrain):
    wall_terrain[10, :] = OBSTACLE
    assert AStar().plan(wall_terrain, (2, 2), (18, 2)) is None
    assert AStar().plan(wall_terrain, (10, 2), (18, 2)) is None


def test_elevation_limit_blocks_cliff():
    t = np.zeros((10, 10))
    t[5:, :] = 100.0
    assert AStar(max_elevation_diff=5.0).plan(t, (0, 0), (9, 0)) is None
    assert AStar(max_elevation_diff=500.0).plan(t, (0, 0), (9, 0)) is not None


def test_rrt_star_valid_path(wall_terrain):
    path = RRTStar(seed=3, max_iter=3000).plan(wall_terrain, (2, 2), (18, 2))
    assert path is not None
    assert path[0] == (2.0, 2.0) and path[-1] == (18.0, 2.0)
    for (x0, y0), (x1, y1) in zip(path, path[1:], strict=False):
        for s in np.linspace(0, 1, 20):
            x, y = x0 + s * (x1 - x0), y0 + s * (y1 - y0)
            assert wall_terrain[int(x), int(y)] != OBSTACLE


def test_rrt_star_deterministic_with_seed(wall_terrain):
    a = RRTStar(seed=7).plan(wall_terrain, (2, 2), (18, 2))
    b = RRTStar(seed=7).plan(wall_terrain, (2, 2), (18, 2))
    assert a == b
