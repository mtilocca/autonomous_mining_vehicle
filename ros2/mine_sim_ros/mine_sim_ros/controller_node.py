"""Path follower: Stanley lateral + PID longitudinal.

Sub:  plan (Path), gps/fix (position), odom (heading + speed, i.e. IMU/wheel-odometry stand-in)
Pub:  cmd_vel (Twist: linear.x speed, angular.z yaw rate = v*tan(delta)/L)
"""

from __future__ import annotations

import math

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node
from sensor_msgs.msg import NavSatFix

from mine_sim.control import PIDController, StanleyLateralController
from mine_sim.geo import geodetic_to_local
from mine_sim_ros.common import declare_terrain_params, quat_to_yaw


class ControllerNode(Node):
    def __init__(self) -> None:
        super().__init__("controller")
        declare_terrain_params(self)
        self.declare_parameter("wheelbase", 3.0)
        self.declare_parameter("target_speed", 3.0)
        self.declare_parameter("goal_tolerance", 2.0)
        self.declare_parameter("rate_hz", 20.0)
        self.L = self.get_parameter("wheelbase").value
        self.stanley = StanleyLateralController(k_p=2.0, wheelbase_length=self.L)
        self.pid = PIDController(1.0, 0.1, 0.0, max_integral=2.0, max_output=2.0)
        self.dt = 1.0 / self.get_parameter("rate_hz").value

        self.path: list[tuple[float, float]] = []
        self.pos: tuple[float, float] | None = None
        self.heading = 0.0
        self.speed = 0.0
        self.cmd_speed = 0.0

        self.create_subscription(Path, "plan", self._on_plan, 1)
        self.create_subscription(NavSatFix, "gps/fix", self._on_fix, 10)
        self.create_subscription(Odometry, "odom", self._on_odom, 10)
        self.pub = self.create_publisher(Twist, "cmd_vel", 10)
        self.create_timer(self.dt, self._step)

    def _on_plan(self, m: Path) -> None:
        self.path = [(p.pose.position.x, p.pose.position.y) for p in m.poses]
        self.pid.reset()
        self.get_logger().info(f"new plan: {len(self.path)} waypoints")

    def _on_fix(self, f: NavSatFix) -> None:
        lat0, lon0 = self.get_parameter("origin_lat").value, self.get_parameter("origin_lon").value
        self.pos = geodetic_to_local(f.latitude, f.longitude, lat0, lon0)

    def _on_odom(self, o: Odometry) -> None:
        self.heading = quat_to_yaw(o.pose.pose.orientation)
        self.speed = o.twist.twist.linear.x

    def _step(self) -> None:
        cmd = Twist()
        if len(self.path) >= 2 and self.pos is not None:
            gx, gy = self.path[-1]
            d_goal = math.hypot(gx - self.pos[0], gy - self.pos[1])
            if d_goal < self.get_parameter("goal_tolerance").value:
                self.path = []
                self.get_logger().info("goal reached")
            else:
                delta = self.stanley.compute_steering(
                    self.pos[0], self.pos[1], self.heading, self.path, speed=self.speed
                )
                self.pid.set_setpoint(min(self.get_parameter("target_speed").value, 0.5 * d_goal + 0.3))
                accel = max(-1.5, min(1.5, self.pid.update(self.speed, self.dt)))
                self.cmd_speed = max(0.0, self.speed + accel * self.dt)
                cmd.linear.x = self.cmd_speed
                cmd.angular.z = self.cmd_speed * math.tan(delta) / self.L
        self.pub.publish(cmd)


def main() -> None:
    rclpy.init()
    node = ControllerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
