"""PID controller with anti-windup and output clamp."""

from __future__ import annotations


class PIDController:
    def __init__(
        self, kp: float, ki: float, kd: float, max_integral: float, max_output: float
    ) -> None:
        self.kp, self.ki, self.kd = kp, ki, kd
        self.max_integral = max_integral
        self.max_output = max_output
        self.setpoint = 0.0
        self.last_error: float | None = None
        self.integral = 0.0

    def set_setpoint(self, setpoint: float) -> None:
        self.setpoint = setpoint

    def reset(self) -> None:
        self.last_error = None
        self.integral = 0.0

    def update(self, current_value: float, dt: float) -> float:
        if dt <= 0.0:
            raise ValueError("dt must be positive")
        error = self.setpoint - current_value
        self.integral = max(min(self.integral + error * dt, self.max_integral), -self.max_integral)
        # no derivative kick on the first sample
        derivative = 0.0 if self.last_error is None else (error - self.last_error) / dt
        self.last_error = error
        out = self.kp * error + self.ki * self.integral + self.kd * derivative
        return max(min(out, self.max_output), -self.max_output)
