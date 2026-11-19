from __future__ import annotations

import numpy as np

from rid_localization.core.state import VehicleState
from rid_localization.trajectories.base import Trajectory


class StationaryTrajectory(Trajectory):

    def __init__(
        self,
        position,
        yaw: float = 0.0,
    ):
        self.position = np.asarray(position, dtype=float)
        self.yaw = float(yaw)

        if self.position.shape != (3,):
            raise ValueError("position must contain exactly 3 values")

    def state_at(self, t: float) -> VehicleState:
        return VehicleState(
            position=self.position.copy(),
            velocity=np.zeros(3),
            acceleration=np.zeros(3),
            yaw=self.yaw,
        )