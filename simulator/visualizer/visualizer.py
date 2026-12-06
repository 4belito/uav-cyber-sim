"""Visualizer module."""

from __future__ import annotations

from abc import ABC, abstractmethod
from typing import TYPE_CHECKING, Generic

from simulator.entities import SimVehicle, VehT

if TYPE_CHECKING:
    from contextlib import AbstractContextManager

    from simulator.helpers.coordinates import GRAPose
    from simulator.oracle import Oracle
    from simulator.runtime.manifest import VisualizerClockManifest


class Visualizer(ABC, Generic[VehT]):
    """Abstract base class for simulation visualizers."""

    def __init__(self, gra_origin: GRAPose) -> None:
        self.gra_origin = gra_origin
        self.vehicles: dict[int, VehT] = {}
        # Set by `configure_seeded` before `launch` in a seeded run only.
        self.seed: int | None = None
        self.clock_step_s: float | None = None

    def configure_seeded(self, seed: int, clock_step_s: float) -> None:
        """
        Prepare a seeded (reproducible) run; called before `launch`.

        `seed` seeds the visualizer's own randomness, `clock_step_s` is the
        conductor's step. A visualizer that simulates nothing ignores both.
        """
        self.seed = seed
        self.clock_step_s = clock_step_s

    @property
    def shares_physics(self) -> bool:
        """
        Whether the vehicles fly in one simulated world this visualizer runs.

        In a seeded run every SITL then gates that world, so one that leaves
        must be let go at once (`ClockSettings.stop_departed_simulators`).
        """
        return False

    def clock_manifest(self) -> VisualizerClockManifest | None:
        """Describe how this visualizer joined a seeded run's clock, if it did."""
        return None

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

    def overlays(self, oracle: Oracle) -> list[AbstractContextManager[object]]:
        """
        Return the live drawings to keep up while `Simulator.run()` flies.

        Each is entered when the flying starts and exited when it ends. None by
        default; Gazebo draws localization estimates and vehicle traces.
        """
        return []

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
