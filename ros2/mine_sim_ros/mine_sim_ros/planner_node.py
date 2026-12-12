"""Plan on demand.

Sub:  /map (OccupancyGrid, latched), gps/fix (start), goal_pose (PoseStamped, frame map; RViz '2D Goal Pose')
Pub:  plan (nav_msgs/Path)
Params: planner = astar | dijkstra | rrt*
"""

from __future__ import annotations

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid, Path
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import NavSatFix

from mine_sim.geo import geodetic_to_local
from mine_sim.planning import AStar, Dijkstra, RRTStar, path_length
from mine_sim.terrain import OBSTACLE
from mine_sim_ros.common import declare_terrain_params


def make_planner(name: str):
    return {"astar": AStar, "dijkstra": Dijkstra, "rrt*": RRTStar}[name]()


class PlannerNode(Node):
    def __init__(self) -> None:
        super().__init__("planner")
        declare_terrain_params(self)
        self.declare_parameter("planner", "astar")
        self.grid: np.ndarray | None = None
        self.start: tuple[float, float] | None = None

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(OccupancyGrid, "map", self._on_map, latched)
        self.create_subscription(NavSatFix, "gps/fix", self._on_fix, 10)
        self.create_subscription(PoseStamped, "goal_pose", self._on_goal, 10)
        self.pub = self.create_publisher(Path, "plan", 1)

    def _on_map(self, m: OccupancyGrid) -> None:
        occ = np.array(m.data, dtype=np.int8).reshape(m.info.height, m.info.width).T  # -> [x, y]
        self.grid = np.where(occ >= 50, OBSTACLE, 0.0)
        self.get_logger().info(f"map received {self.grid.shape}")

    def _on_fix(self, f: NavSatFix) -> None:
        lat0, lon0 = self.get_parameter("origin_lat").value, self.get_parameter("origin_lon").value
        self.start = geodetic_to_local(f.latitude, f.longitude, lat0, lon0)

    def _on_goal(self, g: PoseStamped) -> None:
        if self.grid is None or self.start is None:
            self.get_logger().warn("no map / GPS fix yet; ignoring goal")
            return
        w, h = self.grid.shape
        clamp = lambda v, hi: min(max(v, 0.0), hi - 1.0)  # noqa: E731
        s = (clamp(self.start[0], w), clamp(self.start[1], h))
        goal = (clamp(g.pose.position.x, w), clamp(g.pose.position.y, h))
        name = self.get_parameter("planner").value
        path = make_planner(name).plan(self.grid, s, goal)
        if path is None:
            self.get_logger().warn(f"{name}: no path {s} -> {goal}")
            return
        msg = Path()
        msg.header.frame_id, msg.header.stamp = "map", self.get_clock().now().to_msg()
        for x, y in path:
            p = PoseStamped()
            p.header = msg.header
            p.pose.position.x, p.pose.position.y = float(x), float(y)
            p.pose.orientation.w = 1.0
            msg.poses.append(p)
        self.pub.publish(msg)
        self.get_logger().info(f"{name}: {len(path)} waypoints, {path_length(path):.1f} m")


def main() -> None:
    rclpy.init()
    node = PlannerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
