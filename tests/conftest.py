import numpy as np
import pytest

from mine_sim import OBSTACLE, TerrainMap


@pytest.fixture
def wall_terrain():
    """20x20 flat map with a vertical wall at x=10 and a gap at y=15."""
    t = np.zeros((20, 20))
    t[10, :15] = OBSTACLE
    return t


@pytest.fixture
def terrain_map():
    tm = TerrainMap(60, 60, slope_percentage=1.0, seed=1)
    tm.add_random_obstacles(60)
    tm.terrain[5, 5] = tm.terrain[50, 50] = 0.0
    return tm
