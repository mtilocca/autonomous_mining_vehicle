# Autonomous Mine Truck Simulation

Simulation of an autonomous haul truck: terrain with obstacles, path planning (A*, Dijkstra, RRT*),
Stanley/PID control, bicycle-model dynamics and a GPS-RTK sensor model, plus ROS 2 wrapper nodes.

## Layout

```
src/mine_sim/
  terrain.py        TerrainMap (elevation grid, -1 = obstacle)
  planning/         Planner protocol; AStar, Dijkstra, RRTStar
  control/          PIDController, StanleyLateralController, AdaptiveCruiseControl3D
  dynamics/         BicycleModel3D
  sensing/          GPSRTKSimulator (quality-dependent noise, seedable)
  navigation.py     NavigationSystem: plan -> follow (GPS-in-the-loop) -> replan
  geo.py            local ENU <-> lat/lon
  viz.py            matplotlib plots (optional)
examples/           demo_navigation.py
tests/              pytest suite
ros2/               mine_sim_ros: rclpy nodes (see ros2/README.md)
data/               sample terrain .npy files
```

## Quick start

```bash
python -m venv .venv && source .venv/bin/activate
pip install -e '.[dev]'
pytest -q && ruff check .
python examples/demo_navigation.py --planner astar          # or dijkstra | rrt*
```

```python
from mine_sim import TerrainMap
from mine_sim.planning import AStar
from mine_sim.navigation import NavigationSystem, summarize

tm = TerrainMap(100, 100, seed=0); tm.add_random_obstacles(100)
nav = NavigationSystem(tm, AStar(), seed=0)
nav.plan((10, 10), (85, 85))
print(summarize(nav, nav.run()))
```

Any object with `plan(terrain, start, goal) -> path | None` is a valid planner.

## Roadmap
1. ~~Package, tests, CI~~ (done)
2. C++ core (`nanobind`) for planners / sensors / batched dynamics
3. Hybrid A*, slope-aware traversability cost, better vehicle dynamics, ROS 2 / Nav2 integration
