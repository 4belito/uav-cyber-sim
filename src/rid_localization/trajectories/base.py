from __future__ import annotations

from abc import ABC, abstractmethod

from rid_localization.core.state import VehicleState


class Trajectory(ABC):
    """
    Base interface for all vehicle trajectories.

    A trajectory maps simulation time -> VehicleState.
    """

    @abstractmethod
    def state_at(self, t: float) -> VehicleState:
        """
        Return the vehicle state at time t.

        Parameters
        ----------
        t:
            Simulation time [s].
        """
        raise NotImplementedError