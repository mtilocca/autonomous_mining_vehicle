import numpy as np

from mine_sim.navigation import NavigationMode, NavigationSystem, summarize
from mine_sim.planning import AStar
from mine_sim.sensing import GPSQuality, GPSRTKSimulator


def test_gps_deterministic_with_seed(terrain_map):
    a = GPSRTKSimulator(terrain_map, seed=5).get_gps_reading((20, 20, 0))
    b = GPSRTKSimulator(terrain_map, seed=5).get_gps_reading((20, 20, 0))
    assert (a.x, a.y, a.quality) == (b.x, b.y, b.quality)


def test_gps_error_scales_with_quality(terrain_map):
    sim = GPSRTKSimulator(terrain_map, seed=0, multipath_probability=0.0)
    errs = {}
    for q in (GPSQuality.RTK_FIXED, GPSQuality.STANDARD_GPS):
        e = [np.hypot(*np.subtract(sim._add_errors((30, 30, 0), q)[:2], (30, 30))) for _ in range(500)]
        errs[q] = np.mean(e)
    assert errs[GPSQuality.RTK_FIXED] < 0.1 < errs[GPSQuality.STANDARD_GPS]


def test_gps_stats_keys(terrain_map):
    sim = GPSRTKSimulator(terrain_map, seed=0)
    stats = sim.get_performance_stats(sim.simulate_trajectory([(5, 5), (30, 30)], 5))
    assert stats["total_readings"] == 5 and stats["rms_error"] >= 0


def test_truck_reaches_goal(terrain_map):
    nav = NavigationSystem(terrain_map, AStar(), seed=0)
    assert nav.plan((5, 5), (50, 50)) is not None
    states = nav.run()
    assert nav.mode is NavigationMode.ARRIVED
    assert summarize(nav, states)["cte_max"] < 3.0


def test_plan_failure_sets_mode(terrain_map):
    terrain_map.terrain[40:, :] = -1  # goal region walled off
    nav = NavigationSystem(terrain_map, AStar(), seed=0)
    assert nav.plan((5, 5), (50, 50)) is None
    assert nav.mode is NavigationMode.FAILED
