"""Plan with A* or RRT*, then drive the truck with GPS-in-the-loop control.

    python examples/demo_navigation.py --planner astar --save out.png --no-show
"""

from __future__ import annotations

import argparse

from mine_sim import TerrainMap
from mine_sim.navigation import NavigationSystem, summarize
from mine_sim.planning import AStar, Dijkstra, RRTStar
from mine_sim.viz import plot_navigation

PLANNERS = {"astar": AStar, "dijkstra": Dijkstra, "rrt*": lambda: RRTStar(seed=0)}


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--planner", choices=PLANNERS, default="astar")
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--save")
    ap.add_argument("--no-show", action="store_true")
    args = ap.parse_args()

    terrain = TerrainMap(100, 100, slope_percentage=1.0, seed=args.seed)
    terrain.add_random_obstacles(150)
    start, goal = (10, 10), (85, 85)
    terrain.terrain[start] = terrain.terrain[goal] = 0.0

    nav = NavigationSystem(terrain, PLANNERS[args.planner](), seed=args.seed)
    if nav.plan(start, goal) is None:
        raise SystemExit("no path found")
    states = nav.run()
    for k, v in summarize(nav, states).items():
        print(f"{k:>16}: {v}")
    plot_navigation(terrain, nav.path, states, args.planner, show=not args.no_show, save_path=args.save)


if __name__ == "__main__":
    main()
