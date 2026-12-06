"""Visualizer module."""

from __future__ import annotations

from abc import ABC, abstractmethod
from typing import TYPE_CHECKING, Generic

from simulator.entities import SimVehicle, VehT

if TYPE_CHECKING:
    from simulator.helpers.coordinates import GRAPose


class Visualizer(ABC, Generic[VehT]):
    """Abstract base class for simulation visualizers."""

    def __init__(self, gra_origin: GRAPose) -> None:
        self.gra_origin = gra_origin
        self.vehicles: dict[int, VehT] = {}

    @property
    @abstractmethod
    def name(self) -> str:
        """Name of the visualizer."""
        pass

    @abstractmethod
    def launch(self, port_offsets: dict[int, int]) -> None:
        """Launch the visualizer."""
        pass

    @abstractmethod
    def gra_home(self, vehicle: SimVehicle) -> GRAPose:
        """Return the home position for a given Vehicle."""
        pass

    @abstractmethod
    def get_visvehicle(self, vehicle: SimVehicle) -> VehT:
        """Convert a Vehicle to the visualizer-specific vehicle type."""
        pass

    @abstractmethod
    def preview(self) -> None:
        """Show a static preview visualization."""
        pass

    def stop(self) -> None:
        """Release what `launch` started in this process (nothing by default)."""

    def sitl_param_files(self, vehicle: SimVehicle) -> list[str]:
        """Add parameter files stacked last on a vehicle's SITL `--defaults`."""
        return []

    def add_sitl_args(self, vehicle: SimVehicle) -> list[str]:
        """Add optional SITL arguments for a vehicle."""
        return []

    def add_vehicle(self, vehicle: SimVehicle) -> None:
        """Add a vehicle to the visualizer."""
        visveh = self.get_visvehicle(vehicle)
        self.vehicles[vehicle.sysid] = visveh

    def remove_vehicle(self, sysid: int) -> bool:
        """Remove a vehicle by system ID."""
        if sysid in self.vehicles:
            del self.vehicles[sysid]
            return True
        return False

    @property
    def num_vehicles(self) -> int:
        """Return the number of vehicles in the visualizer."""
        return len(self.vehicles)

    def __str__(self):
        return self.name
