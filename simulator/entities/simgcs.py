"""Simulator GCS configuration entity."""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import TYPE_CHECKING

from simulator.localization.estimate import estimates_path, read_rid_estimates

if TYPE_CHECKING:
    from pathlib import Path

    from simulator.control.spec import ControllerSpec
    from simulator.entities.simvehicle import SimVehicle, SimVehicles
    from simulator.helpers.processes import SimProcesses
    from simulator.localization import RIDEstimate


@dataclass
class SimGCS:
    """
    Simulator GCS configuration: which vehicles a ground station monitors and how.

    A GCS monitors zero or more vehicles, and a vehicle may be monitored by zero,
    one or several GCSs. `SimGCS.vehicles` and `SimVehicle.owner_gcs` /
    `SimVehicle.monitor_gcs` are the two sides of that many-to-many relation.
    `own` / `monitor` are the *only* way to establish it — there is no
    constructor argument on either class and no other method that does — so
    every link states its role outright; each raises `ValueError` if it would
    contradict an existing assignment instead of silently doing something
    else. `remove_vehicle` is the one way to undo either.

    `owned_vehicles` / `monitored_vehicles` split `vehicles` explicitly by
    role; they are computed, not stored — `SimVehicle.owner_gcs` is the single
    place ownership is ever recorded, so there is no second copy to fall out of
    sync and nothing to reconcile between the two sides.

    Fields:

    - `vehicles` — every vehicle this GCS watches, owned or not; set only via
      `own` / `monitor` / `remove_vehicle`, never at construction. `repr`/
      `compare` are off to avoid recursing back through `SimVehicle.owner_gcs`
      / `SimVehicle.monitor_gcs`.
    - `record_positions` — when set, log each vehicle's `GLOBAL_POSITION_INT` to
      `data/trajectories_<name>.pkl`, read by `Oracle.plot_trajectories(gcss=True)`.
    - `verbose` / `terminals` / `suppress` — override the Simulator-wide defaults
      for this GCS only; leave `None` to inherit them.
    - `controllers` — what the GCS does to or with its vehicles beyond
      monitoring, as `ControllerSpec`s (`simulator.control`), run in the order
      added; set via `add`, never at construction:
      - `GCSIntervention` — take over an owned vehicle while a trigger holds;
      - `RSSILocalization` / `DopplerLocalization` — localize Remote ID
        transmitters from the observers' (`SimVehicle.report_rid_rx`)
        reception reports, logged to `data/rid_estimates_<name>.jsonl` (read
        back with `rid_estimates`); at most one per GCS;
      - `ObserverGame` — steer owned observers in the Doppler game, after a
        `DopplerLocalization` (whose UKF the game starts or resets).
      Each spec's `check` validates it against the GCS at launch.
    """

    name: str
    record_positions: bool = False
    verbose: int | None = None
    terminals: SimProcesses | None = None
    suppress: SimProcesses | None = None
    controllers: list[ControllerSpec] = field(
        default_factory=lambda: [], init=False, repr=False, compare=False
    )
    vehicles: SimVehicles = field(
        default_factory=lambda: [], init=False, repr=False, compare=False
    )

    def __repr__(self) -> str:
        """Show the monitored sysids and which of them this GCS owns."""
        return (
            f"SimGCS(name={self.name!r}, monitors={self.sysids}, "
            f"owns={self.owned_sysids}, record_positions={self.record_positions}"
        )

    @property
    def rid_estimates_path(self) -> Path:
        """JSONL file this GCS's Remote ID localizer writes (see `controllers`)."""
        return estimates_path(self.name)

    def rid_estimates(self) -> list[RIDEstimate]:
        """Return the transmitter position estimates of the last run, oldest first."""
        return read_rid_estimates(self.rid_estimates_path)

    @property
    def sysids(self) -> list[int]:
        """System IDs of the monitored vehicles, in assignment order."""
        return [veh.sysid for veh in self.vehicles]

    @property
    def owned_vehicles(self) -> SimVehicles:
        """
        The monitored vehicles this GCS owns.

        A GCS owns a vehicle when it is that vehicle's `owner_gcs`; it then
        launches that vehicle's OS processes.
        """
        return [veh for veh in self.vehicles if veh.owner_gcs is self]

    @property
    def monitored_vehicles(self) -> SimVehicles:
        """The monitored vehicles this GCS does *not* own — it only watches them."""
        return [veh for veh in self.vehicles if veh.owner_gcs is not self]

    @property
    def owned_sysids(self) -> list[int]:
        """System IDs of `owned_vehicles`."""
        return [veh.sysid for veh in self.owned_vehicles]

    @property
    def monitored_sysids(self) -> list[int]:
        """System IDs of `monitored_vehicles`."""
        return [veh.sysid for veh in self.monitored_vehicles]

    def own(self, vehicle: SimVehicle) -> None:
        """
        Become `vehicle`'s owner: launch and control its OS processes.

        Raises `ValueError` if a *different* GCS already owns it — ownership
        never changes hands silently. Idempotent if this GCS already owns it.
        Registers `vehicle` in `self.vehicles` too, if it wasn't already.
        """
        if not any(veh is vehicle for veh in self.vehicles):
            self.vehicles.append(vehicle)
        if vehicle.owner_gcs is not None and vehicle.owner_gcs is not self:
            raise ValueError(
                f"Vehicle {vehicle.sysid} is already owned by "
                f"{vehicle.owner_gcs.name!r}; cannot also make "
                f"{self.name!r} its owner."
            )
        vehicle.owner_gcs = self

    def monitor(self, vehicle: SimVehicle) -> None:
        """
        Watch `vehicle`'s telemetry without owning it.

        Raises `ValueError` if this GCS already owns `vehicle` — demote it
        with `remove_vehicle` first if that's really what you want, rather
        than silently downgrading ownership here. Idempotent if this GCS
        already monitors it. Registers `vehicle` in `self.vehicles` too, if
        it wasn't already.
        """
        if not any(veh is vehicle for veh in self.vehicles):
            self.vehicles.append(vehicle)
        if vehicle.owner_gcs is self:
            raise ValueError(
                f"{self.name!r} already owns vehicle {vehicle.sysid}; "
                "cannot also add it as monitor-only."
            )
        if self not in vehicle.monitor_gcs:
            vehicle.monitor_gcs.append(self)

    def remove_vehicle(self, vehicle: SimVehicle) -> None:
        """
        Stop monitoring `vehicle`, unlinking both sides of the relation.

        If this GCS was the owner, the first remaining `monitor_gcs` entry (if
        any) is promoted to `owner_gcs` — same as a plain list losing its head.
        Drops every controller bound to `vehicle` too (`ControllerSpec.involves`:
        its intervention, or an `ObserverGame` it observes in): none carries
        over to a promoted owner (which never passed their owner checks) or may
        linger if this GCS later re-attaches as a monitor — a monitor-only GCS
        has no command channel to run one.
        """
        self.vehicles = [veh for veh in self.vehicles if veh is not vehicle]
        self.controllers = [
            c for c in self.controllers if not c.involves(vehicle.sysid)
        ]
        if vehicle.owner_gcs is self:
            vehicle.owner_gcs = (
                vehicle.monitor_gcs.pop(0) if vehicle.monitor_gcs else None
            )
        else:
            vehicle.monitor_gcs = [
                gcs for gcs in vehicle.monitor_gcs if gcs is not self
            ]

    def add(self, spec: ControllerSpec) -> None:
        """
        Add a controller to this GCS (see `controllers`).

        Specs run in the order added, so add a dependency (e.g. a
        `DopplerLocalization`) before what uses it (an `ObserverGame`).
        Vehicle-dependent checks run at launch, once ownership is final.
        """
        self.controllers.append(spec)

    def check_controllers(self) -> None:
        """Validate every controller against this GCS; `ValueError` if one can't run."""
        for spec in self.controllers:
            spec.check(self)
