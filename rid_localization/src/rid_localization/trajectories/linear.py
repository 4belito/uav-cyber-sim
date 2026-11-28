from __future__ import annotations

import numpy as np

from rid_localization.core.state import VehicleState
from rid_localization.trajectories.base import Trajectory


class LinearTrajectory(Trajectory):
    """
    Constant-velocity 3-D trajectory.

    p(t) = p0 + v * t
    """

    def __init__(
        self,
        initial_position,
        velocity,
    ):
        self.initial_position = np.asarray(
            initial_position,
            dtype=float,
        )

        self.velocity = np.asarray(
            velocity,
            dtype=float,
        )

        if self.initial_position.shape != (3,):
            raise ValueError(
                "initial_position must contain exactly 3 values"
            )

        if self.velocity.shape != (3,):
            raise ValueError(
                "velocity must contain exactly 3 values"
            )

    def state_at(self, t: float) -> VehicleState:

        t = float(t)

        position = (
            self.initial_position
            + self.velocity * t
        )

        horizontal_speed = np.linalg.norm(
            self.velocity[:2]
        )

        if horizontal_speed > 1e-12:
            yaw = np.arctan2(
                self.velocity[1],
                self.velocity[0],
            )
        else:
            yaw = 0.0

        return VehicleState(
            position=position,
            velocity=self.velocity.copy(),
            acceleration=np.zeros(3),
            yaw=yaw,
        )