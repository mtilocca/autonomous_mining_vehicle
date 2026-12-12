"""Simulated truck + sensors.

Sub:  cmd_vel (Twist: linear.x = speed [m/s], angular.z = yaw rate [rad/s])
Pub:  odom (Odometry; ground truth heading/speed), gps/fix (NavSatFix, RTK error model),
      /map (OccupancyGrid, latched), TF map->base_link
"""

from __future__ import annotations

import math

import rclpy
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import NavSatFix, NavSatStatus
from tf2_ros import TransformBroadcaster

from mine_sim.dynamics import BicycleModel3D
from mine_sim.geo import local_to_geodetic
from mine_sim.sensing import GPSQuality, GPSRTKSimulator
from mine_sim.terrain import OBSTACLE
from mine_sim_ros.common import build_terrain, declare_terrain_params, yaw_to_quat

_STATUS = {
    GPSQuality.NO_FIX: NavSatStatus.STATUS_NO_FIX,
    GPSQuality.STANDARD_GPS: NavSatStatus.STATUS_FIX,
    GPSQuality.DGPS: NavSatStatus.STATUS_SBAS_FIX,
    GPSQuality.RTK_FLOAT: NavSatStatus.STATUS_GBAS_FIX,
    GPSQuality.RTK_FIXED: NavSatStatus.STATUS_GBAS_FIX,
}


class VehicleSimNode(Node):
    def __init__(self) -> None:
        super().__init__("vehicle_sim")
        declare_terrain_params(self)
        self.declare_parameter("wheelbase", 3.0)
        self.declare_parameter("max_steer", 0.61)
        self.declare_parameter("start_x", 10.0)
        self.declare_parameter("start_y", 10.0)
        self.declare_parameter("start_heading", 0.78)
        self.declare_parameter("rate_hz", 20.0)
        self.declare_parameter("gps_rate_hz", 10.0)

        self.terrain = build_terrain(self)
        sx, sy = self.get_parameter("start_x").value, self.get_parameter("start_y").value
        self.terrain.terrain[int(sx), int(sy)] = 0.0  # keep the spawn cell free
        self.gps = GPSRTKSimulator(self.terrain, seed=self.get_parameter("map_seed").value)
        self.L = self.get_parameter("wheelbase").value
        self.truck = BicycleModel3D(length=self.L, x=sx, y=sy, heading=self.get_parameter("start_heading").value)
        self.cmd = Twist()

        self.lat0 = self.get_parameter("origin_lat").value
        self.lon0 = self.get_parameter("origin_lon").value

        self.create_subscription(Twist, "cmd_vel", lambda m: setattr(self, "cmd", m), 10)
        self.odom_pub = self.create_publisher(Odometry, "odom", 10)
        self.fix_pub = self.create_publisher(NavSatFix, "gps/fix", 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        self.map_pub = self.create_publisher(OccupancyGrid, "map", latched)
        self.tf = TransformBroadcaster(self)

        self._publish_map()
        dt = 1.0 / self.get_parameter("rate_hz").value
        self.dt = dt
        self.create_timer(dt, self._step)
        self.create_timer(1.0 / self.get_parameter("gps_rate_hz").value, self._publish_gps)

    def _publish_map(self) -> None:
        msg = OccupancyGrid()
        msg.header.frame_id = "map"
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.info.resolution = 1.0
        msg.info.width, msg.info.height = self.terrain.width, self.terrain.length
        msg.info.origin.orientation.w = 1.0
        # OccupancyGrid is row-major with x fastest: data[y*width + x]
        msg.data = [100 if v == OBSTACLE else 0 for v in self.terrain.terrain.T.ravel()]
        self.map_pub.publish(msg)

    def _step(self) -> None:
        v = self.cmd.linear.x
        w = self.cmd.angular.z
        steer = 0.0 if abs(v) < 1e-3 else math.atan(self.L * w / v)
        max_s = self.get_parameter("max_steer").value
        steer = max(-max_s, min(max_s, steer))
        self.truck.update(steer, v, 0.0, 0.0, self.dt)
        self.truck.z = self.terrain.elevation_at(self.truck.x, self.truck.y)

        now = self.get_clock().now().to_msg()
        qx, qy, qz, qw = yaw_to_quat(self.truck.heading)

        odom = Odometry()
        odom.header.stamp, odom.header.frame_id, odom.child_frame_id = now, "map", "base_link"
        odom.pose.pose.position.x, odom.pose.pose.position.y = self.truck.x, self.truck.y
        odom.pose.pose.orientation.z, odom.pose.pose.orientation.w = qz, qw
        odom.twist.twist.linear.x = v
        odom.twist.twist.angular.z = w
        self.odom_pub.publish(odom)

        tf = TransformStamped()
        tf.header.stamp, tf.header.frame_id, tf.child_frame_id = now, "map", "base_link"
        tf.transform.translation.x, tf.transform.translation.y = self.truck.x, self.truck.y
        tf.transform.rotation.x, tf.transform.rotation.y, tf.transform.rotation.z, tf.transform.rotation.w = qx, qy, qz, qw
        self.tf.sendTransform(tf)

    def _publish_gps(self) -> None:
        r = self.gps.get_gps_reading((self.truck.x, self.truck.y, self.truck.z))
        msg = NavSatFix()
        msg.header.stamp, msg.header.frame_id = self.get_clock().now().to_msg(), "base_link"
        msg.latitude, msg.longitude = local_to_geodetic(r.x, r.y, self.lat0, self.lon0)
        msg.altitude = r.elevation
        msg.status.status = _STATUS[r.quality]
        msg.status.service = NavSatStatus.SERVICE_GPS
        # accuracy_horizontal is a 95 % radius -> sigma ~ acc/2 ; covariance in m^2 (ENU)
        sig_h, sig_v = r.accuracy_horizontal / 2.0, r.accuracy_vertical / 2.0
        msg.position_covariance = [sig_h**2, 0.0, 0.0, 0.0, sig_h**2, 0.0, 0.0, 0.0, sig_v**2]
        msg.position_covariance_type = NavSatFix.COVARIANCE_TYPE_APPROXIMATED
        self.fix_pub.publish(msg)


def main() -> None:
    rclpy.init()
    node = VehicleSimNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
