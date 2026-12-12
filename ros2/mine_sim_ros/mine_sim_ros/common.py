"""Shared helpers for the nodes: terrain construction from parameters, quaternion <-> yaw."""

from __future__ import annotations

import math

from mine_sim import TerrainMap


def declare_terrain_params(node) -> None:
    node.declare_parameter("map_width", 100)
    node.declare_parameter("map_length", 100)
    node.declare_parameter("map_seed", 0)
    node.declare_parameter("num_obstacles", 150)
    node.declare_parameter("origin_lat", -23.36)  # fictional site; any value works
    node.declare_parameter("origin_lon", 119.73)


def build_terrain(node) -> TerrainMap:
    """Every node builds the same map from the same params (seeded) - no map server needed."""
    p = node.get_parameter
    tm = TerrainMap(p("map_width").value, p("map_length").value, slope_percentage=0.0, seed=p("map_seed").value)
    tm.add_random_obstacles(p("num_obstacles").value)
    return tm


def yaw_to_quat(yaw: float) -> tuple[float, float, float, float]:
    return 0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0)


def quat_to_yaw(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
