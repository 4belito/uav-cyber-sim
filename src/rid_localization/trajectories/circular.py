from __future__ import annotations

import numpy as np

from rid_localization.core.state import VehicleState
from rid_localization.trajectories.base import Trajectory


class CircularTrajectory(Trajectory):
    """
    Horizontal circular trajectory at constant altitude.

    Parameters
    ----------
    center:
        [x, y, z] center of the circle.

    radius:
        Radius [m].

    speed:
        Tangential speed [m/s].

    initial_angle:
        Initial angular position [rad].

    clockwise:
        If True, travel clockwise.
    """

    def __init__(
        self,
        center,
        radius: float,
        speed: float,
        initial_angle: float = 0.0,
        clockwise: bool = False,
    ):
        self.center = np.asarray(center, dtype=float)

        if self.center.shape != (3,):
            raise ValueError(
                "center must contain exactly 3 values"
            )

        self.radius = float(radius)
        self.speed = float(speed)
        self.initial_angle = float(initial_angle)
        self.clockwise = bool(clockwise)

        if self.radius <= 0:
            raise ValueError("radius must be positive")

        if self.speed < 0:
            raise ValueError("speed cannot be negative")

        direction = -1.0 if clockwise else 1.0

        self.angular_rate = (
            direction * self.speed / self.radius
        )

    def state_at(self, t: float) -> VehicleState:

        t = float(t)

        theta = (
            self.initial_angle
            + self.angular_rate * t
        )

        omega = self.angular_rate
        r = self.radius

        position = np.array([
            self.center[0] + r * np.cos(theta),
            self.center[1] + r * np.sin(theta),
            self.center[2],
        ])

        velocity = np.array([
            -r * omega * np.sin(theta),
             r * omega * np.cos(theta),
             0.0,
        ])

        acceleration = np.array([
            -r * omega**2 * np.cos(theta),
            -r * omega**2 * np.sin(theta),
            0.0,
        ])

        yaw = np.arctan2(
            velocity[1],
            velocity[0],
        )

        return VehicleState(
            position=position,
            velocity=velocity,
            acceleration=acceleration,
            yaw=yaw,
        )