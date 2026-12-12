import math

import pytest

from mine_sim.control import PIDController, StanleyLateralController
from mine_sim.dynamics import BicycleModel3D

LINE = [(0.0, 0.0), (50.0, 0.0), (100.0, 0.0)]


def test_pid_clamps_output_and_windup():
    pid = PIDController(1.0, 1.0, 0.0, max_integral=2.0, max_output=5.0)
    pid.set_setpoint(100.0)
    for _ in range(100):
        out = pid.update(0.0, 0.1)
    assert out == 5.0 and pid.integral == 2.0


def test_pid_first_step_has_no_derivative_kick():
    pid = PIDController(0.0, 0.0, 1.0, 1.0, 100.0)
    pid.set_setpoint(10.0)
    assert pid.update(0.0, 0.1) == 0.0


def test_pid_rejects_bad_dt():
    with pytest.raises(ValueError):
        PIDController(1, 0, 0, 1, 1).update(0.0, 0.0)


def test_stanley_on_path_steers_straight():
    c = StanleyLateralController(wheelbase_length=3.0)
    assert c.compute_steering(10.0, 0.0, 0.0, LINE, speed=3.0) == pytest.approx(0.0, abs=1e-9)


def test_stanley_steers_back_toward_path_both_sides():
    c = StanleyLateralController(wheelbase_length=3.0)
    left = c.compute_steering(10.0, 2.0, 0.0, LINE, speed=3.0)  # left of path -> turn right
    right = c.compute_steering(10.0, -2.0, 0.0, LINE, speed=3.0)
    assert left < 0 < right
    assert c.last_cross_track < 0  # last call was right of path


def test_stanley_corrects_heading_error():
    c = StanleyLateralController(wheelbase_length=3.0)
    assert c.compute_steering(10.0, 0.0, 0.3, LINE, speed=3.0) < 0


def test_stanley_converges_closed_loop():
    c = StanleyLateralController(k_p=2.0, wheelbase_length=3.0)
    truck = BicycleModel3D(length=3.0, x=0.0, y=4.0, heading=0.0)
    for _ in range(400):
        d = c.compute_steering(truck.x, truck.y, truck.heading, LINE, speed=3.0)
        truck.update(d, 3.0, 0.0, 0.0, dt=0.1)
    assert abs(truck.y) < 0.1 and abs(truck.heading) < 0.05


def test_bicycle_constant_steer_makes_circle():
    L, delta, v = 2.0, 0.3, 1.0
    truck = BicycleModel3D(length=L)
    r = L / math.tan(delta)
    n, dt = 20000, 0.001
    for _ in range(n):
        truck.update(delta, v, 0.0, 0.0, dt)
    # after one full lap (2*pi*r/v seconds) returns near origin; here check radius from centre
    cx, cy = 0.0, r
    assert math.hypot(truck.x - cx, truck.y - cy) == pytest.approx(r, rel=0.01)


def test_stanley_single_waypoint_aims_at_it():
    c = StanleyLateralController(wheelbase_length=3.0)
    assert c.compute_steering(0.0, 0.0, 0.0, [(10.0, 5.0)]) > 0
    with pytest.raises(ValueError):
        c.compute_steering(0.0, 0.0, 0.0, [])
