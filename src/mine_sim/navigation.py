"""GPS-in-the-loop navigation: plan -> follow (Stanley + PID speed + bicycle model) -> replan."""

from __future__ import annotations

import math
from dataclasses import dataclass
from enum import Enum

import numpy as np

from mine_sim.control import PIDController, StanleyLateralController
from mine_sim.dynamics import BicycleModel3D
from mine_sim.planning import Path, Planner, path_length
from mine_sim.sensing import GPSQuality, GPSRTKSimulator
from mine_sim.terrain import OBSTACLE, TerrainMap


class NavigationMode(Enum):
    PLANNING = "planning"
    FOLLOWING = "following"
    REPLANNING = "replanning"
    ARRIVED = "arrived"
    FAILED = "failed"


@dataclass
class NavigationState:
    time: float
    position: tuple[float, float, float]  # ground truth
    gps_position: tuple[float, float, float]  # what the vehicle "sees"
    heading: float
    speed: float
    steering: float
    segment: int
    cross_track_error: float  # signed, from GPS position
    gps_quality: GPSQuality


class NavigationSystem:
    def __init__(
        self,
        terrain_map: TerrainMap,
        planner: Planner,
        gps: GPSRTKSimulator | None = None,
        wheelbase: float = 3.0,
        target_speed: float = 3.0,
        waypoint_tolerance: float = 2.0,
        replan_threshold: float = 5.0,
        replan_patience: int = 5,
        seed: int | None = None,
    ) -> None:
        self.terrain_map = terrain_map
        self.planner = planner
        self.gps = gps or GPSRTKSimulator(terrain_map, seed=seed)
        self.wheelbase = wheelbase
        self.target_speed = target_speed
        self.waypoint_tolerance = waypoint_tolerance
        self.replan_threshold = replan_threshold
        self.replan_patience = replan_patience

        self.stanley = StanleyLateralController(k_p=2.0, wheelbase_length=wheelbase)
        self.speed_pid = PIDController(kp=1.0, ki=0.1, kd=0.0, max_integral=2.0, max_output=2.0)
        self.max_accel = 1.5

        self.path: Path = []
        self.goal: tuple[float, float] | None = None
        self.mode = NavigationMode.PLANNING
        self.replans = 0

    def plan(self, start: tuple[float, float], goal: tuple[float, float]) -> Path | None:
        path = self.planner.plan(self.terrain_map.terrain, start, goal)
        self.goal = goal
        if path is None or len(path) < 2:
            self.mode = NavigationMode.FAILED if path is None else NavigationMode.ARRIVED
            self.path = path or []
            return path
        self.path = path
        self.mode = NavigationMode.FOLLOWING
        return path

    @property
    def planned_length(self) -> float:
        return path_length(self.path)

    def run(self, dt: float = 0.1, max_time: float = 600.0) -> list[NavigationState]:
        if len(self.path) < 2 or self.goal is None:
            return []
        p0, p1 = self.path[0], self.path[1]
        heading0 = math.atan2(p1[1] - p0[1], p1[0] - p0[0])
        truck = BicycleModel3D(length=self.wheelbase, x=p0[0], y=p0[1], heading=heading0)
        tm = self.terrain_map
        states: list[NavigationState] = []
        off_track = 0
        t = 0.0

        while self.mode is NavigationMode.FOLLOWING and t < max_time:
            truck.z = tm.elevation_at(truck.x, truck.y)
            fix = self.gps.get_gps_reading((truck.x, truck.y, truck.z), timestamp=t)
            gx, gy = fix.x, fix.y

            dist_goal = math.hypot(self.goal[0] - gx, self.goal[1] - gy)
            if dist_goal < self.waypoint_tolerance:
                self.mode = NavigationMode.ARRIVED
                break

            steer = self.stanley.compute_steering(
                gx, gy, truck.heading, self.path, speed=truck.velocity
            )
            cte = self.stanley.last_cross_track

            # slow down approaching goal; PID tracks the speed setpoint
            self.speed_pid.set_setpoint(min(self.target_speed, 0.5 * dist_goal + 0.3))
            accel = float(np.clip(self.speed_pid.update(truck.velocity, dt), -self.max_accel, self.max_accel))
            v = max(0.0, truck.velocity + accel * dt)

            states.append(
                NavigationState(
                    t, (truck.x, truck.y, truck.z), (fix.x, fix.y, fix.elevation),
                    truck.heading, truck.velocity, steer, self.stanley.last_segment, cte, fix.quality,
                )
            )

            off_track = off_track + 1 if abs(cte) > self.replan_threshold else 0
            if off_track >= self.replan_patience:
                self.mode = NavigationMode.REPLANNING
                start = (min(max(gx, 0), tm.width - 1), min(max(gy, 0), tm.length - 1))
                new = (
                    self.planner.plan(tm.terrain, start, self.goal)
                    if tm.terrain[int(start[0]), int(start[1])] != OBSTACLE
                    else None
                )
                if new and len(new) >= 2:
                    self.path, self.replans, off_track = new, self.replans + 1, 0
                self.mode = NavigationMode.FOLLOWING

            truck.update(steer, v, 0.0, 0.0, dt)
            t += dt

        return states


def summarize(system: NavigationSystem, states: list[NavigationState]) -> dict:
    """Headline metrics for a run."""
    if not states:
        return {"mode": system.mode.value}
    gps_err = np.array([math.dist(s.position[:2], s.gps_position[:2]) for s in states])
    cte = np.abs([s.cross_track_error for s in states])
    return {
        "mode": system.mode.value,
        "duration_s": states[-1].time,
        "planned_length": system.planned_length,
        "replans": system.replans,
        "gps_rms_error": float(np.sqrt((gps_err**2).mean())),
        "cte_mean": float(cte.mean()),
        "cte_max": float(cte.max()),
    }
