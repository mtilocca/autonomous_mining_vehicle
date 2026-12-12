"""Stanley lateral controller (Hoffmann et al., 2007) on a polyline path."""

from __future__ import annotations

import math
from collections.abc import Sequence

import numpy as np


def wrap_angle(a: float) -> float:
    return (a + math.pi) % (2.0 * math.pi) - math.pi


class StanleyLateralController:
    """delta = heading_error + atan(k * cross_track / (v + k_soft)).

    Cross-track error is signed and measured from the *front axle* to the nearest point on the
    path polyline; heading error is against the path tangent at that point.
    """

    def __init__(
        self,
        k_p: float = 1.0,
        wheelbase_length: float = 2.0,
        k_soft: float = 1.0,
        max_steer: float = math.radians(35.0),
    ) -> None:
        self.k_p = k_p
        self.wheelbase_length = wheelbase_length
        self.k_soft = k_soft
        self.max_steer = max_steer
        self.last_cross_track = 0.0
        self.last_segment = 0

    def compute_steering(
        self,
        vehicle_x: float,
        vehicle_y: float,
        vehicle_heading: float,
        waypoints: Sequence[tuple[float, float]],
        speed: float = 1.0,
        start_segment: int = 0,
    ) -> float:
        """Steering angle [rad]. ``(vehicle_x, vehicle_y)`` is the rear axle position."""
        pts = np.asarray(waypoints, dtype=float)
        if len(pts) == 0:
            raise ValueError("need at least one waypoint")
        if len(pts) == 1:  # only the goal left: aim straight at it
            self.last_cross_track = 0.0
            self.last_segment = start_segment
            to_goal = math.atan2(pts[0][1] - vehicle_y, pts[0][0] - vehicle_x)
            delta = wrap_angle(to_goal - vehicle_heading)
            return float(np.clip(delta, -self.max_steer, self.max_steer))

        fx = vehicle_x + self.wheelbase_length * math.cos(vehicle_heading)
        fy = vehicle_y + self.wheelbase_length * math.sin(vehicle_heading)
        p = np.array([fx, fy])

        a = pts[start_segment:-1]
        d = pts[start_segment + 1 :] - a
        seg_len2 = np.maximum((d * d).sum(axis=1), 1e-12)
        t = np.clip(((p - a) * d).sum(axis=1) / seg_len2, 0.0, 1.0)
        closest = a + t[:, None] * d
        dist2 = ((closest - p) ** 2).sum(axis=1)
        k = int(dist2.argmin())

        tangent = d[k]
        path_heading = math.atan2(tangent[1], tangent[0])
        to_vehicle = p - closest[k]
        # signed: >0 when the vehicle is left of the path direction
        cross = (tangent[0] * to_vehicle[1] - tangent[1] * to_vehicle[0]) / math.sqrt(seg_len2[k])

        self.last_cross_track = float(cross)
        self.last_segment = start_segment + k

        heading_error = wrap_angle(path_heading - vehicle_heading)
        delta = heading_error - math.atan2(self.k_p * cross, speed + self.k_soft)
        return float(np.clip(delta, -self.max_steer, self.max_steer))
