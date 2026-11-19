from __future__ import annotations

from rid_localization.core.state import VehicleState
from rid_localization.trajectories.base import Trajectory


class Vehicle:
    """
    A simulated aerial vehicle following a trajectory.

    The Vehicle itself does not define how it moves.
    Motion is delegated to the assigned Trajectory object.
    """

    def __init__(
        self,
        vehicle_id: str,
        trajectory: Trajectory,
    ):
        self.vehicle_id = str(vehicle_id)
        self.trajectory = trajectory

        self._state: VehicleState | None = None

    @property
    def state(self) -> VehicleState:
        """
        Current vehicle state.

        update() must be called at least once before
        accessing the state.
        """
        if self._state is None:
            raise RuntimeError(
                f"Vehicle {self.vehicle_id} "
                "has not been updated yet."
            )

        return self._state

    def update(self, t: float) -> VehicleState:
        """
        Update the vehicle state according to its trajectory.

        Parameters
        ----------
        t:
            Simulation time [s].

        Returns
        -------
        VehicleState
            Updated vehicle state.
        """

        self._state = self.trajectory.state_at(t)

        return self._state

    def __repr__(self) -> str:
        return (
            f"Vehicle("
            f"id={self.vehicle_id!r}, "
            f"trajectory="
            f"{self.trajectory.__class__.__name__}"
            f")"
        )